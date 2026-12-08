# mask_geometry

把**一個物體的 mask** 加上**對齊好的深度影像**與**相機內參**，算出這個物體在相機座標系下的 3D 幾何：點雲、質心、擬合平面（平面可能沒有，見〈PlaneStatus〉）（D25、D34）。規格見 [vision_depth#1](https://github.com/ycpss91255-lab/vision_depth/issues/1)。

> 目前只有純 Rust 核心 crate `mask_geometry_core`（`core/`），不 import ROS（D9）。ROS 2 外層還沒做，見〈目前未完成〉。

## 輸入輸出（核心層）

入口：`mask_geometry_core::compute(&Mask, &DepthImage, &Intrinsics, &Params) -> Result<Geometry, GeometryError>`

### 輸入

| 名稱 | 型別 | 說明 |
|---|---|---|
| mask | `Mask { width, height, data: Vec<bool> }` | row-major（`data[v * width + u]`），`true` 為物體像素 |
| 深度 | `DepthImage { width, height, data: Vec<f32> }` | 與 mask 對齊、同尺寸；單位**公尺**；row-major |
| 內參 | `Intrinsics { fx, fy, cx, cy }` | 針孔模型，單位像素；只用內參，外參由機器人 tf 負責（D28） |
| 參數 | `Params` | 見〈參數〉 |

**無效深度**（不產生點、不計入有效點數）：`0`（沒有讀值）、`NaN`、`±inf`，以及落在 `[min_depth_m, max_depth_m]` 閉區間之外的值。

> 相機常見的 16UC1（毫米）深度，轉成公尺由之後的 ROS 外層處理；核心只吃公尺。

### 反投影慣例

像素座標取整數索引（`u` = 欄、`v` = 列，**不加 0.5**），`z` = 深度：

```
x = (u - cx) · z / fx
y = (v - cy) · z / fy
```

### 輸出 `Geometry`

| 欄位 | 說明 |
|---|---|
| `points` | mask 內所有有效深度點（含離群點），相機座標系、公尺，依 row-major 像素順序 |
| `centroid` | 質心（公尺）；取哪些點由 `centroid_source` 決定 |
| `centroid_source` | **實際**使用的來源：`AllValid`（所有有效點）或 `PlaneInliers`（精修後平面的 inlier）。要求 `PlaneInliers` 但沒有平面時退回 `AllValid` |
| `plane` | `Option<Plane>`；沒算出平面時為 `None`（ROS 外層把 `None` 轉成全部 NaN：四個平面係數與 `plane_inlier_ratio`、`plane_rmse`） |
| `plane.normal`、`plane.d` | 平面 `n·p + d = 0`；`n` 為單位向量且**朝向相機**（以回報的 `centroid` 判斷：`n·centroid < 0`，因此物體在相機前方時 `d > 0`，`d` 即相機到平面的距離，公尺） |
| `plane.inlier_ratio` | 到最終平面距離 ≤ `ransac_distance_threshold_m` 的點佔所有有效點的比例，`[0, 1]` |
| `plane.rmse_m` | inlier 到平面距離的 RMS（公尺） |
| `plane_status` | `PlaneStatus`：平面是否算出、沒算出的原因；`Fitted` ⇔ `plane.is_some()` |

平面擬合：RANSAC（3 點取樣、決定性亂數）選出 inlier 最多的假設 → 對其 inlier 做最小平方（TLS）精修 → 以精修後平面重新計算 inlier 比例與 RMS。相同輸入與 `ransac_seed` 會得到位元完全相同的結果。

### PlaneStatus

平面品質不足**不是** FAILED：照樣輸出 `points` 與 `centroid`，`plane = None`，`plane_status` 說明原因。

| 狀態 | 何時 |
|---|---|
| `Fitted` | 平面擬合成功且通過品質檢查，`plane` 為 `Some` |
| `Disabled` | `plane_fit_enabled = false`（優先於其他狀態，不看點數） |
| `TooFewPoints { found, required }` | 有效點數 < `min_plane_points`（但至少 1 點） |
| `Collinear` | RANSAC 找不到「非退化且有 inlier」的 3 點樣本（例如點完全共線），或精修用的 inlier 近似共線（散佈矩陣特徵值 λ_mid ≤ `1e-9`·λ_max，例如單列或單欄 mask） |
| `NoInliers` | 精修後平面的 inlier 數為 0（即使 `min_inlier_ratio = 0`） |
| `LowInlierRatio { ratio, min }` | 精修後 inlier 比例 `ratio` 低於 `min_inlier_ratio` |

## 參數

全部可調（D38）。下表「建議預設值」是目前核心測試使用的基準值，**暫定**；正式預設值之後只放在 `config/mask_geometry.param.yaml` 並以 schema 驗證（D46、D50），以該檔為準。

| 參數 | 型別 | 建議預設值 | 限制 | 說明 |
|---|---|---|---|---|
| `min_depth_m` | f64 | `0.1` | `>= 0` | 有效深度下限（含） |
| `max_depth_m` | f64 | `10.0` | `> min_depth_m` | 有效深度上限（含） |
| `plane_fit_enabled` | bool | `true` | — | `false` 時不擬合平面，`plane_status = Disabled` |
| `min_plane_points` | usize | `10` | `>= 3`（即使停用平面擬合也檢查） | 有效點少於此數 → 不擬合平面，`TooFewPoints` |
| `ransac_distance_threshold_m` | f64 | `0.01` | `> 0` | 點到平面距離 ≤ 此值算 inlier |
| `ransac_max_iterations` | usize | `200` | `>= 1` | RANSAC 取樣次數（固定次數，不提早結束） |
| `ransac_seed` | u64 | `42` | — | RANSAC 亂數種子，確保結果可重現 |
| `min_inlier_ratio` | f64 | `0.5` | `[0, 1]` | 最終 inlier 比例低於此 → 不回報平面，`LowInlierRatio` |
| `centroid_source` | `CentroidSource` | `AllValid` | `AllValid`／`PlaneInliers` | 質心取所有有效點或平面 inlier；沒有平面時一律 `AllValid` |

`Params::validate()` 會檢查上述限制（NaN 一律拒絕），`compute` 一開始也會呼叫它。

## FAILED 原因

FAILED 只有兩類：輸入錯誤，以及 mask 內沒有任何有效深度點（沒有質心可算）。`compute` 失敗時回傳 `GeometryError`，其 `Display` 文字即 FAILED 的說明（含相關數字）：

| 錯誤 | 何時發生 | 訊息範例 |
|---|---|---|
| `InvalidParams(String)` | 參數不符〈參數〉的限制（含 NaN） | `invalid parameters: min_plane_points 2 must be >= 3` |
| `InvalidIntrinsics(String)` | `fx`／`fy` 不是有限正數，或 `cx`／`cy` 不是有限值（主點在影像外但有限是允許的） | `invalid intrinsics: fx 0 must be finite and > 0` |
| `SizeMismatch { mask, depth }` | mask 與深度的 `(width, height)` 不同 | `mask size 64x48 does not match depth size 32x24` |
| `DataLengthMismatch { which, expected, actual }` | mask 或深度的 `data.len()` 不等於 `width * height`（`which` 為 `"mask"` 或 `"depth"`）；在任何索引前檢查，不會 panic | `depth data length 100 does not match width*height 3072` |
| `NoValidDepth { masked_pixels }` | mask 內沒有任何有效深度點（含空 mask、全部無效深度）；`masked_pixels` 為 mask 為 `true` 的像素數。即使停用平面擬合也是 FAILED | `no valid depth point in mask (1280 masked pixels)` |

檢查順序：參數 → 內參 → 尺寸 → 資料長度 → 有效點（0 個 → `NoValidDepth`）→ 平面（`Disabled`／`TooFewPoints`／RANSAC＋精修／`Collinear`／`NoInliers`／`LowInlierRatio`）→ 質心（`PlaneInliers` 且有平面 → 精修後 inlier 的質心；否則所有有效點的質心並回報 `AllValid`）→ 法向量依該質心定向。

共線判斷的兩個門檻是程式內的私有常數（`core/src/plane.rs`，不是參數；都與尺度無關，不受物體距離影響）：

- `DEGENERATE_SAMPLE_MAX_SIN = 1e-9`：RANSAC 3 點樣本的兩條邊 `a`、`b` 若 `|a×b| <= 1e-9·|a|·|b|`（兩邊夾角的 sin ≤ 1e-9），視為退化，跳過這次取樣。
- `MIN_INLIER_SPREAD_RATIO = 1e-9`：精修時 inlier 散佈矩陣的特徵值須滿足 λ_mid > 1e-9·λ_max，否則（點近似共線，平面不唯一）→ `Collinear`。

## 測試

在本目錄執行（只在 Docker 內跑，映像 `rust:1-bookworm`）：

```sh
just test   # cargo test --workspace
just lint   # clippy + rustfmt
```

核心測試不需要 ROS，涵蓋：正對平面＋矩形 mask（第一刀）、傾斜平面、反投影公式與順序、無效深度與深度範圍、2 mm 高斯雜訊、20% 離群點（`AllValid` 質心含離群點、`PlaneInliers` 質心排除離群點）、FAILED（參數含 NaN、內參、尺寸、資料長度、沒有有效深度點）、各種 `PlaneStatus`（停用、點太少、單列／單欄共線、零 inlier、inlier 比例不足）與 `PlaneInliers` 退回 `AllValid`、`Fitted` ⇔ `plane.is_some()` 不變式、決定性。

## 目前未完成

依 Parallel mode 只先做純 Rust 核心；以下等上游到位：

- **ROS 2 外層 crate（`ros/`，rclrs）**：訂閱 `SegmentationResult`、`Frame` 並以 `request_id` 配對，每個 request 發一則 `ObjectGeometryArray`（每個物體一個 `ObjectGeometry` 項目）；16UC1 毫米轉公尺。等 [vision_interfaces#1](https://github.com/ycpss91255-lab/vision_interfaces/issues/1)（訊息與 Rust bindings）與範本 [ros_node-rs#1](https://github.com/ycpss91255-lab/ros_node-rs/issues/1)。
- **`module.toml`**（輸入輸出 port 宣告）與排程器整合：等 [pipeline_scheduler#2](https://github.com/ycpss91255-lab/pipeline_scheduler/issues/2)。
- **`config/mask_geometry.param.yaml` ＋ schema**（正式預設值，D46、D50）、Dockerfile：隨 ros_node-rs 範本。
- **CI**：目前 repo 根目錄的 `.github/workflows/gate.yml`（必要 check `gate`，在 Docker 內跑 `just test`）是暫用 gate；ros_node-rs 範本到位後改用範本的 CI。
- 質心、平面表示、法向量方向與「平面品質不足不算 FAILED」已依 `ObjectGeometry` 的決定定案；ROS 外層負責把 `plane = None` 轉成 NaN。
