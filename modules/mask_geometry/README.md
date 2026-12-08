# mask_geometry

把**一個物體的 mask** 加上**對齊好的深度影像**與**相機內參**，算出這個物體在相機座標系下的 3D 幾何：點雲、中心點、擬合平面（D25、D34）。規格見 [vision_depth#1](https://github.com/ycpss91255-lab/vision_depth/issues/1)。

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
| `points` | mask 內所有有效深度點，相機座標系、公尺，依 row-major 像素順序 |
| `center` | 所有有效點的質心（不是只取平面 inlier） |
| `plane.normal`、`plane.d` | 平面 `n·p + d = 0`；`n` 為單位向量且**朝向相機**（`n·center < 0`，因此物體在相機前方時 `d > 0`，`d` 即相機到平面的距離） |
| `plane.inlier_ratio` | 到最終平面距離 ≤ `ransac_distance_threshold_m` 的點佔所有有效點的比例，`[0, 1]` |
| `plane.rms_error_m` | inlier 到平面距離的 RMS（公尺） |

平面擬合：RANSAC（3 點取樣、決定性亂數）選出 inlier 最多的假設 → 對其 inlier 做最小平方（TLS）精修 → 以精修後平面重新計算 inlier 比例與 RMS。相同輸入與 `ransac_seed` 會得到位元完全相同的結果。

## 參數

全部可調（D38）。下表「建議預設值」是目前核心測試使用的基準值，**暫定**；正式預設值之後只放在 `config/mask_geometry.param.yaml` 並以 schema 驗證（D46、D50），以該檔為準。

| 參數 | 型別 | 建議預設值 | 限制 | 說明 |
|---|---|---|---|---|
| `min_depth_m` | f64 | `0.1` | `>= 0` | 有效深度下限（含） |
| `max_depth_m` | f64 | `10.0` | `> min_depth_m` | 有效深度上限（含） |
| `min_valid_points` | usize | `10` | `>= 3` | 有效點少於此數 → FAILED |
| `ransac_distance_threshold_m` | f64 | `0.01` | `> 0` | 點到平面距離 ≤ 此值算 inlier |
| `ransac_max_iterations` | usize | `200` | `>= 1` | RANSAC 取樣次數（固定次數，不提早結束） |
| `ransac_seed` | u64 | `42` | — | RANSAC 亂數種子，確保結果可重現 |
| `min_inlier_ratio` | f64 | `0.5` | `[0, 1]` | 最終 inlier 比例低於此 → FAILED |

`Params::validate()` 會檢查上述限制（NaN 一律拒絕），`compute` 一開始也會呼叫它。

## FAILED 原因

`compute` 失敗時回傳 `GeometryError`，其 `Display` 文字即 FAILED 的說明（含相關數字）：

| 錯誤 | 何時發生 | 訊息範例 |
|---|---|---|
| `InvalidParams(String)` | 參數不符〈參數〉的限制（含 NaN） | `invalid parameters: min_valid_points 2 must be >= 3` |
| `InvalidIntrinsics(String)` | `fx`／`fy` 不是有限正數，或 `cx`／`cy` 不是有限值（主點在影像外但有限是允許的） | `invalid intrinsics: fx 0 must be finite and > 0` |
| `SizeMismatch { mask, depth }` | mask 與深度的 `(width, height)` 不同 | `mask size 64x48 does not match depth size 32x24` |
| `DataLengthMismatch { which, expected, actual }` | mask 或深度的 `data.len()` 不等於 `width * height`（`which` 為 `"mask"` 或 `"depth"`）；在任何索引前檢查，不會 panic | `depth data length 100 does not match width*height 3072` |
| `TooFewValidPoints { found, required }` | mask 內有效深度點少於 `min_valid_points`（含空 mask） | `too few valid depth points in mask: found 2, required 10` |
| `PlaneFitFailed(String)` | 以下任一：RANSAC 找不到「非退化且有 inlier」的 3 點樣本（例如點完全共線）；精修用的 inlier 近似共線（散佈矩陣特徵值 λ_mid ≤ `1e-9`·λ_max，例如單列或單欄 mask）；精修後平面的 inlier 數為 0（即使 `min_inlier_ratio = 0` 也算失敗）；最終 inlier 比例低於 `min_inlier_ratio` | `plane fit failed: inlier ratio 0.1234 (379/3072) below min_inlier_ratio 0.9` |

檢查順序：參數 → 內參 → 尺寸 → 資料長度 → 有效點數 → 平面擬合。

共線判斷的兩個門檻是程式內的私有常數（`core/src/plane.rs`，不是參數；都與尺度無關，不受物體距離影響）：

- `DEGENERATE_SAMPLE_MAX_SIN = 1e-9`：RANSAC 3 點樣本的兩條邊 `a`、`b` 若 `|a×b| <= 1e-9·|a|·|b|`（兩邊夾角的 sin ≤ 1e-9），視為退化，跳過這次取樣。
- `MIN_INLIER_SPREAD_RATIO = 1e-9`：精修時 inlier 散佈矩陣的特徵值須滿足 λ_mid > 1e-9·λ_max，否則（點近似共線，平面不唯一）→ `PlaneFitFailed`。

## 測試

在本目錄執行（只在 Docker 內跑，映像 `rust:1-bookworm`）：

```sh
just test   # cargo test --workspace
just lint   # clippy + rustfmt（目前映像沒有這兩個元件，暫時跑不起來）
```

核心測試不需要 ROS，涵蓋：正對平面＋矩形 mask（第一刀）、傾斜平面、反投影公式與順序、無效深度與深度範圍、2 mm 高斯雜訊、20% 離群點（中心點含離群點）、各種 FAILED（參數含 NaN、內參、尺寸、資料長度、有效點太少、單列／單欄共線、零 inlier、inlier 比例不足）、決定性。

## 目前未完成

依 Parallel mode 只先做純 Rust 核心；以下等上游到位：

- **ROS 2 外層 crate（`ros/`，rclrs）**：訂閱 `SegmentationResult`、`Frame` 並以 `request_id` 配對，每個物體發一則 `ObjectGeometry`；16UC1 毫米轉公尺。等 [vision_interfaces#1](https://github.com/ycpss91255-lab/vision_interfaces/issues/1)（訊息與 Rust bindings）與範本 [ros_node-rs#1](https://github.com/ycpss91255-lab/ros_node-rs/issues/1)。
- **`module.toml`**（輸入輸出 port 宣告）與排程器整合：等 [pipeline_scheduler#2](https://github.com/ycpss91255-lab/pipeline_scheduler/issues/2)。
- **`config/mask_geometry.param.yaml` ＋ schema**（正式預設值，D46、D50）、Dockerfile：隨 ros_node-rs 範本。
- **CI 必要 check `gate`**：隨範本。
- **`just lint`**：目前的暫用映像沒有 clippy／rustfmt。
- 規格暫定項目（之後可能依 `ObjectGeometry` 定義調整）：中心點定義、平面表示與法向量方向、平面品質不足是否算 FAILED。
