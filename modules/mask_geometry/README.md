# mask_geometry

把**一個物體的 mask** 加上**對齊好的深度影像**與**相機內參**，算出這個物體在相機座標系下的 3D 幾何：點雲、質心、擬合平面（平面可能沒有，見〈PlaneStatus〉）（D25、D34）。規格見 [vision_depth#1](https://github.com/ycpss91255-lab/vision_depth/issues/1)。

模組目錄是一個完整的 ROS 2 node（照 ros_node-rs 範本與其 `doc/node-spec.md`）：

| 路徑 | 內容 |
|---|---|
| `core/` | 純 Rust 核心 crate `mask_geometry_core`，不 import ROS（D9） |
| `ros/` | ROS 2 外層 crate／套件 `mask_geometry_ros`（rclrs 0.8，ROS 2 Humble）：node `mask_geometry` 與健康檢查指令 `node_ready` |
| `config/mask_geometry.param.yaml` | 全部參數的預設值（程式內不寫預設值） |
| `schema/mask_geometry.schema.json` | 參數檔的 JSON Schema |
| `launch/mask_geometry.launch.xml` | launch 檔 |
| `module.toml` | 給 pipeline_scheduler 的輸入輸出宣告 |
| `Dockerfile`、`justfile` | 測試映像與 `just test`／`just lint`／`just e2e` |

由排程器指揮（`StepCommand`／`StepStatus`／接線公告，pipeline_scheduler `v0.2.0-rc2`），見〈配對與排程器整合〉。

## ROS 介面

### node

- node 名稱 `mask_geometry`（套件 `mask_geometry_ros`，執行檔 `mask_geometry`）；一般 node（非 lifecycle）。
- 跑多份時以 namespace 區分，不改 node 名稱；所有 topic 都是 private（`~/...`），不發布到全域 topic。
- 介面型別固定 vision_interfaces `v0.1.0`。

```sh
ros2 launch mask_geometry_ros mask_geometry.launch.xml                      # repo 參數檔
ros2 launch mask_geometry_ros mask_geometry.launch.xml deploy_param_file:=<部署參數檔>
ros2 run mask_geometry_ros mask_geometry --ros-args -r __ns:=/vision \
  --params-file <share>/config/mask_geometry.param.yaml -p centroid_source:=plane_inliers
```

### topic

port 與 `module.toml` 一致；實際 topic 名稱由參數 `topics.<input|output>.<port>` 決定。

| 方向 | port | 預設 topic | 型別 | 預設 QoS |
|---|---|---|---|---|
| 輸入 | `frame` | `~/input/frame` | `vision_interfaces/msg/Frame` | reliable、volatile、keep_last 10 |
| 輸入 | `segmentation` | `~/input/segmentation` | `vision_interfaces/msg/SegmentationResult` | reliable、volatile、keep_last 10 |
| 輸出 | `geometry` | `~/output/geometry` | `vision_interfaces/msg/ObjectGeometryArray` | reliable、volatile、keep_last 10 |

例：namespace `/vision` 下，`~/input/frame` 展開為 `/vision/mask_geometry/input/frame`。

覆蓋順序（後蓋前）：repo 參數檔 < 部署參數檔 < 啟動時 `-p`（不論 `-p` 在命令列的位置，由 `mask_geometry_ros::params` 保證）。remap `-r ~/input/frame:=...` 只在 `topics.input.frame` 維持預設值時生效；與 `-p` 同時給時 `-p` 優先。不支援帶 node 名稱前綴的 `-p <node>:<name>:=...`（rclrs 0.8 會忽略）。

rcl 本身不保證這個順序：給兩個 `--params-file` 時，後一個檔案的值會蓋過命令列的 `-p`。因此 `mask_geometry_ros::params::cli_param_args` 從命令列取出 `--ros-args` 區段內的 `-p`／`--param` 規則（區段到 `--` 或參數結尾為止，可有多段），原樣以 node 專屬參數（rclrs `NodeOptions::arguments`）再交給 node 一次；node 專屬參數的優先權高於所有全域參數（含參數檔）。規則原樣傳遞，值的型別解讀與 rcl 相同。topic 名稱參數的值原樣交給 rcl，由 rcl 展開 `~`，所以 remap 只在參數維持預設值時對得上，`-p` 自然優先，程式內沒有合併邏輯。

### 輸入轉換

| 來源 | 轉換 |
|---|---|
| `Frame.depth` | `16UC1`（毫米，`0` = 沒有讀值）÷ 1000 → 公尺；`32FC1`（公尺）直接用；其他 encoding → 請求 FAILED。依 `step` 讀列（忽略列尾填充），遵守 `is_bigendian` |
| `Frame.camera_info.k` | `fx = k[0]`、`cx = k[2]`、`fy = k[4]`、`cy = k[5]`；只用內參（D28），範圍檢查由核心做 |
| `Instance.mask` | `mono8`，非 0 = 物體像素；必須與深度影像同尺寸 |

### 配對與排程器整合

本 node 是排程器的一個步驟（pipeline_scheduler `v0.2.0-rc2` 的整合套件 `pipeline_scheduler_step`，`StepNode`）：

- `frame`、`segmentation` 是 paired input：套件以 `header.request_id` 配對，到達順序不拘，保留最近 `scheduler.input_buffer` 個 request_id 的輸入。
- 只在收到自己步驟（`scheduler.step`）的 ONCE `StepCommand` 且兩個輸入都到齊時處理；沒有指令的資料不處理。STARTED 由套件發出。
- 處理成功：發一則 `ObjectGeometryArray`，回報 DONE；沒有物體被跳過時 detail 為空字串，有物體被跳過時 detail 是跳過清單（例 `skipped 1 object: A/3: no valid depth point in mask (8 masked pixels)`），並以 WARN 記錄。
- 處理失敗：回報 FAILED（detail 為原因），不發資料，並以 ERROR 記錄 request_id 與原因；原因見〈失敗規則〉。
- ONCE 先到、輸入還沒到齊時，由套件等候輸入（逾時處理依 pipeline_scheduler 的契約）。
- `StepCommand.skipped_inputs` 列出的 port 這次不等，套件對該 port 不提供輸入（即使已收到資料）。`frame`、`segmentation` 都是必要輸入，任一被列出就回報 FAILED，detail 依 port 順序點名（例 `required inputs skipped: frame`）；列出的名稱不是本步驟的 port 時忽略。
- 不支援 CONTINUOUS（未註冊 `on_continuous`）。
- `scheduler.wiring.enabled` 為 true 時，套件依排程器的接線公告改變 port 的 topic。

### 輸出 `ObjectGeometryArray`

- `header`：照抄 `SegmentationResult.header`（`RequestHeader`：request_id、stamp、frame_id）。
- `geometries`：每個成功的物體一個 `ObjectGeometry`，依 instance 順序；`prompt_name` 取自 `SegmentationResult`，`instance_id` 取自該 instance。

| `ObjectGeometry` 欄位 | 內容 |
|---|---|
| `centroid` | 質心（`geometry_msgs/Point`，公尺，相機座標系），來源見 `centroid_source` |
| `points` | `sensor_msgs/PointCloud2`：mask 內所有有效點（含平面離群點）；`height = 1`，欄位 `x`／`y`／`z` 為 FLOAT32、little endian，`point_step = 12`，`is_dense = true`；`header` 的 stamp、frame_id 取自 request |
| `plane` | `shape_msgs/Plane` `coef = [a, b, c, d]`，`n·p + d = 0`，n 為朝向相機的單位法向量 |
| `plane_inlier_ratio` | `[0, 1]` |
| `plane_rmse` | 公尺 |

**NaN 平面**：沒有平面時（`plane_fit_enabled = false`，或擬合品質不足：點太少、共線、零 inlier、inlier 比例低於 `min_inlier_ratio`，見〈PlaneStatus〉），`plane.coef` 四個值與 `plane_inlier_ratio`、`plane_rmse` 都是 NaN；`centroid` 與 `points` 照樣輸出。這不是 FAILED。下游以 `isnan(plane_inlier_ratio)` 判斷有沒有平面。

### 失敗規則

一個 request 裡：

- **跳過單一物體**（不放進陣列，其他物體照樣輸出）：mask 不是 `mono8`（訊息引用 encoding）、mask 與深度影像尺寸不同（訊息寫出兩個尺寸）、mask 內沒有任何有效深度點或超過〈適用範圍〉門檻。被跳過的物體以 WARN 記錄，並成為 DONE 的 `StepStatus.detail`（沒有跳過時 detail 為空字串），格式：

  ```text
  skipped 1 object: <prompt_name>/<instance_id>: <原因>
  skipped 2 objects: <prompt_name>/<instance_id>: <原因>; <prompt_name>/<instance_id>: <原因>
  ```

- **整個 request FAILED**（不發訊息，以 ERROR 記錄 request_id 與原因；原因即 FAILED 的 `StepStatus.detail`）：
  - `SegmentationResult` 沒有任何 instance；
  - 每個物體都被跳過（列出每一個 `<prompt_name>/<instance_id>`）；
  - `Frame` 與 `SegmentationResult` 的 request_id 不同（node 內的配對不會發生，純函式仍檢查）；
  - 影格層級的輸入錯誤：深度 encoding 不支援、內參不合法（訊息指出欄位，例如 `fx`）；
  - 必要輸入被 `StepCommand.skipped_inputs` 略過（`required inputs skipped: <port>[, <port>]`，依 frame、segmentation 順序）；
  - 發布 `output/geometry` 失敗（`output/geometry: publish failed: <錯誤>`）。
- 單筆資料失敗不會讓 node 結束；log 依呼叫位置限流（同一位置每秒最多一筆）。
- 啟動失敗（參數缺值、型別或值不合法、無法建立 endpoint）：log 指出參數名稱，以非 0 結束碼結束。

### 就緒與健康檢查

初始化（參數、endpoint、核心）完成後，node 寫入就緒檔 `$ROS_NODE_READY_DIR/<node 完整名稱，去掉開頭 / 並把 / 換成 .>`（未設定時目錄為 `/tmp/ros_node_ready`），內容為 `<pid> <starttime>`；啟動時先刪舊檔，正常結束（含 SIGINT／SIGTERM）時刪除。檢查指令：

```sh
ros2 run mask_geometry_ros node_ready /vision/mask_geometry   # 0 就緒、1 未就緒、2 用法錯誤
```

- `<starttime>` 是 `/proc/<pid>/stat` 的第 22 欄（從最後一個 `)` 之後數，因為程序名稱可能含空白或 `)`）。`node_ready` 要求 PID 存活、不是 zombie，且 starttime 相符，所以 PID 被其他程序重用時不會誤判為就緒；其他內容（例如只有 PID 的舊格式）一律視為未就緒。
- 就緒檔先寫到同目錄的暫存檔再 rename，讀到的一定是完整內容。
- 用法錯誤（結束碼 2）：`-h`／`--help`、沒有或多於一個參數、空名稱。
- `node_ready` 只讀本機狀態，不查詢 ROS graph，速度足以當 Docker healthcheck。
- 程式啟動時先刪除舊就緒檔，避免容器重啟後殘留的檔案被當成就緒。
- rclrs 不安裝 signal handler，所以 node 自己處理 SIGINT／SIGTERM：第一個信號讓 executor 停止 spin，`spin` 返回後刪除就緒檔再結束。handler 只設 `SA_RESTART`、不設 `SA_RESETHAND`：關閉途中再收到 SIGINT 或 SIGTERM（同一種或另一種）仍由同一個 handler 接住，不再做任何事，node 照常刪除就緒檔並以 0 結束。卡住的 node 要以 SIGKILL 結束。

### log

- 核心與外層都只透過 `log` crate 記錄；node 建立後把 node 的 ROS logger 安裝為整個程序的 `log` logger（`mask_geometry_ros::logging::install`，每個程序只能安裝一次；同一程序有多個 node 時，第一個傳入的 node 接收所有記錄），記錄因此進入 rosout。
- 等級對應：trace／debug → DEBUG、info → INFO、warn → WARN、error → ERROR。印出與否由 ROS logger 的等級（`--log-level`）決定，不看 `log` 的 filter。
- 所有記錄以 node 的 logger 名稱、從轉送模組內同一個呼叫位置送出，所以 ROS log 中的檔名、行號與函式指向轉送模組，而不是原本的 `log::warn!`。
- 限流依原本的呼叫位置（`file:line`；沒有位置時用 target）：同一位置每秒最多轉送一筆，不分等級，其餘丟棄。rclrs 內建的限流以呼叫位置為鍵，在這裡只會看到轉送模組的單一位置，所以不能用。

## 輸入輸出（核心層）

入口：`mask_geometry_core::compute(&Mask, &DepthImage, &Intrinsics, &Params) -> Result<Geometry, GeometryError>`

### 輸入

| 名稱 | 型別 | 說明 |
|---|---|---|
| mask | `Mask { width, height, data: Vec<bool> }` | row-major（`data[v * width + u]`），`true` 為物體像素 |
| 深度 | `DepthImage { width, height, data: Vec<f32> }` | 與 mask 對齊、同尺寸；單位**公尺**；row-major |
| 內參 | `Intrinsics { fx, fy, cx, cy }` | 針孔模型，單位像素；只用內參，外參由機器人 tf 負責（D28） |
| 參數 | `Params` | 見〈參數〉 |

**無效深度**（不產生點、不計入有效點數）：`0`（沒有讀值）、`NaN`、`±inf`，以及落在 `[min_depth_m, max_depth_m]` 閉區間之外的值。核心將上下限轉成與深度值相同的 `f32` 精度再比較，`16UC1` 與 `32FC1` 都包含兩端。

> 相機常見的 16UC1（毫米）深度，轉成公尺由 ROS 外層處理（見〈輸入轉換〉）；核心只吃公尺。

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

- RANSAC 固定取樣 `ransac_max_iterations` 次；inlier 數相同時保留較早的假設，假設至少要有 1 個 inlier 才會被保留。
- 亂數產生器是 SplitMix64，取索引時用取餘數（對影像大小的 n，偏差可忽略）。
- 精修用 inlier 散佈矩陣的 3x3 對稱特徵分解（cyclic Jacobi），法向量是最小特徵值的特徵向量，平面通過 inlier 的質心。
- 核心函式庫沒有外部依賴，掃描 example 用 serde_yaml 讀參數。

### PlaneStatus

通過可量測門檻後，若未擬合出平面，照樣輸出 `points` 與 `centroid`，`plane = None`，`plane_status` 說明原因。

| 狀態 | 何時 |
|---|---|
| `Fitted` | 平面擬合成功且通過品質檢查，`plane` 為 `Some` |
| `Disabled` | `plane_fit_enabled = false`（優先於其他狀態，不看點數） |
| `TooFewPoints { found, required }` | 有效點數 < `min_plane_points`（但至少 1 點） |
| `Collinear` | RANSAC 找不到「非退化且有 inlier」的 3 點樣本（例如點完全共線），或精修用的 inlier 近似共線（散佈矩陣特徵值 λ_mid ≤ `1e-9`·λ_max，例如單列或單欄 mask） |
| `NoInliers` | 精修後平面的 inlier 數為 0（即使 `min_inlier_ratio = 0`） |
| `LowInlierRatio { ratio, min }` | 精修後 inlier 比例 `ratio` 低於 `min_inlier_ratio` |

## 參數

全部可調（D38）。預設值**只**在 `config/mask_geometry.param.yaml`（程式內只宣告、不給預設值，`script/lint/param_no_default.sh` 檢查），並以 `schema/mask_geometry.schema.json` 驗證。所有參數都是必要參數：參數檔缺值時 node 啟動失敗並指出參數名稱。

### 核心參數

| 參數 | ROS 型別 | 預設值 | 限制 | 說明 |
|---|---|---|---|---|
| `min_depth_m` | double | `0.1` | `>= 0` | 有效深度下限（含） |
| `max_depth_m` | double | `10.0` | `> min_depth_m` | 有效深度上限（含） |
| `plane_fit_enabled` | bool | `true` | — | `false` 時不擬合平面（`Disabled`，平面欄位為 NaN） |
| `min_valid_points` | integer | `256` | ≥ 1 | 過濾深度後的最低有效點數 |
| `min_centroid_z_m` | double | `0.749` | 有限正數 | 質心 z 下限（m） |
| `max_centroid_z_m` | double | `5.001` | 有限且 ≥ 下限 | 質心 z 上限（m） |
| `max_tilt_deg` | double | `79.0` | [0, 90] | 法線與質心視線夾角上限（°） |
| `max_plane_rmse_m` | double | `0.0012` | 有限且 ≥ 0 | 內點垂距 RMSE 上限（m） |
| `min_plane_points` | integer | `10` | `>= 3`（即使停用平面擬合也檢查） | 有效點少於此數 → 不擬合平面，`TooFewPoints` |
| `ransac_distance_threshold_m` | double | `0.005` | `> 0` | 點到平面距離 ≤ 此值算 inlier |
| `ransac_max_iterations` | integer | `200` | `>= 1` | RANSAC 取樣次數（固定次數，不提早結束） |
| `ransac_seed` | integer | `42` | `>= 0` | RANSAC 亂數種子，確保結果可重現 |
| `min_inlier_ratio` | double | `0.5` | `[0, 1]` | 最終 inlier 比例低於此 → 不回報平面，`LowInlierRatio` |
| `centroid_source` | string | `all_valid` | `all_valid`／`plane_inliers` | 質心取所有有效點或平面 inlier；沒有平面時一律 `all_valid` |

### 外層參數

| 參數 | ROS 型別 | 預設值 | 限制 | 說明 |
|---|---|---|---|---|
| `topics.input.frame` | string | `~/input/frame` | 非空 | `frame` port 的 topic |
| `topics.input.segmentation` | string | `~/input/segmentation` | 非空 | `segmentation` port 的 topic |
| `topics.output.geometry` | string | `~/output/geometry` | 非空 | `geometry` port 的 topic |
| `qos.<input\|output>.<port>.reliability` | string | `reliable` | `reliable`／`best_effort` | 每個 port 各一組 |
| `qos.<input\|output>.<port>.durability` | string | `volatile` | `volatile`／`transient_local` | |
| `qos.<input\|output>.<port>.history` | string | `keep_last` | `keep_last`／`keep_all` | |
| `qos.<input\|output>.<port>.depth` | integer | `10` | `>= 1` | `keep_last` 的深度 |
| `scheduler.step` | string | `mask_geometry` | 非空 | 本 node 回應的步驟名稱（部署參數檔覆蓋） |
| `scheduler.node` | string | `/vision/pipeline_scheduler` | 絕對 node 名稱 | 排程器 node；端點為 `<node>/step_command`、`/step_status`、`/wiring` |
| `scheduler.wiring.enabled` | bool | `true` | | 是否套用接線公告 |
| `scheduler.input_buffer` | integer | `8` | `>= 1` | 保留配對輸入的 request_id 數，見〈配對與排程器整合〉 |

核心層對應的型別：`min_valid_points`、`min_plane_points`、`ransac_max_iterations` 為 `usize`，`ransac_seed` 為 `u64`，`centroid_source` 為 `CentroidSource::{AllValid, PlaneInliers}`；ROS 外層（`mask_geometry_ros::params::core_params`）負責轉換並拒絕負數與未知字串。

`Params::validate()` 會檢查上述限制（NaN 一律拒絕），`compute` 一開始也會呼叫它。

rclrs 在參數 handle 被 drop 時會 undeclare 該參數。因此 `Topic`、`PortQos` 與核心參數的 handle 必須在 node 執行期間一直保留；`main` 把它們留到 `spin` 返回之後。只取出值就丟掉 handle，參數會從 node 上消失。

### 參數檢查腳本

`script/lint/param_schema.sh`（由 `param_schema.py` 實作，需要 python3＋PyYAML＋jsonschema，即測試映像）：以 JSON Schema（Autoware 風格，draft-07）驗證參數檔。

```sh
script/lint/param_schema.sh <param.yaml> <schema.json>
script/lint/param_schema.sh --repo <dir>   # 每個 <dir>/config/<node>.param.yaml 對 <dir>/schema/<node>.schema.json，缺 schema 算失敗
```

結束碼：0 通過；1 違反 schema（每項印 `<file>: <欄位路徑>: <原因>`，或印出缺 schema 的參數檔）；2 用法錯誤、檔案不存在、YAML／JSON 無法解析、schema 本身不合法，或缺少 Python 依賴（工具錯誤，不算違反 schema）。

數值欄位預設接受 `.nan`、`.inf`、`-.inf`。不允許非有限值的欄位要標註 `"format": "finite"`，參數檔該欄位為 NaN 或 ±inf 的浮點數時驗證失敗並寫出欄位名稱；整數一律視為有限。沒有標註的欄位不受影響，其他 `format` 值不檢查。適用範圍的五個參數均使用此標註。

`script/lint/param_no_default.sh <dir>...`：掃描各目錄下的 `*.rs`，找出寫入參數預設值的 rclrs 0.8 `ParameterBuilder` 方法呼叫（`.default(`、`.default_from_iter(`、`.default_string_array(`）。比對前先把註解（`//`、巢狀 `/* */`）與字串、字元常值（含 `b""`、`r""`、`r#""#`、`br#""#`）清空。

結束碼：0 乾淨；1 有違規（每行印 `<file>:<line>: <原因>`）；2 沒有參數、路徑不存在，或 find／awk 出錯（出錯時不當成乾淨）。

已知限制：
- 純文字比對：任何 `.default(` 方法呼叫都算，即使型別不是 `ParameterBuilder`。
- `.` 與方法名稱必須在同一行。
- 以位元組處理：非 ASCII 的字元常值（例如 `'中'`）會被當成 lifetime，只有在剛好遮住或偽造出一個比對時才有影響。
- 只認方法呼叫語法：`ParameterBuilder::default(b, v)` 抓不到。
- `.discriminate(...)` 的 closure 不檢查（尚未決定）。

## FAILED 原因

`compute` 失敗時回傳 `GeometryError`。ROS 將超界物體的首個違規原因寫入 detail，例如 `skipped 1 object: panel/7: valid_points 16 < min_valid_points 256`。全數跳過時回報 FAILED，例如 `every object skipped: panel/7: valid_points 16 < min_valid_points 256`。

| 錯誤 | 何時發生 | 訊息範例 |
|---|---|---|
| `InvalidParams(String)` | 參數不符〈參數〉的限制（含 NaN） | `invalid parameters: min_plane_points 2 must be >= 3` |
| `InvalidIntrinsics(String)` | `fx`／`fy` 不是有限正數，或 `cx`／`cy` 不是有限值（主點在影像外但有限是允許的） | `invalid intrinsics: fx 0 must be finite and > 0` |
| `SizeMismatch { mask, depth }` | mask 與深度的 `(width, height)` 不同 | `mask size 64x48 does not match depth size 32x24` |
| `DataLengthMismatch { which, expected, actual }` | mask 或深度的 `data.len()` 不等於 `width * height`（`which` 為 `"mask"` 或 `"depth"`）；在任何索引前檢查，不會 panic | `depth data length 100 does not match width*height 3072` |
| `OutOfScope(String)` | 超過適用範圍門檻 | `tilt_deg 85.0 > max_tilt_deg 79.0` |
| `NoValidDepth { masked_pixels }` | mask 內沒有任何有效深度點（含空 mask、全部無效深度）；`masked_pixels` 為 mask 為 `true` 的像素數。即使停用平面擬合也跳過 | `no valid depth point in mask (1280 masked pixels)` |

檢查順序：參數 → 內參 → 尺寸 → 資料長度 → 有效點（0 個 → `NoValidDepth`）→ 最低有效點數 → 平面（`Disabled`／`TooFewPoints`／RANSAC＋精修／`Collinear`／`NoInliers`／`LowInlierRatio`）→ 質心（`PlaneInliers` 且有平面 → 精修後 inlier 的質心；否則所有有效點的質心並回報 `AllValid`）→ 質心 z → 有平面時檢查視線角與 RMSE → 法向量依該質心定向。

共線判斷的兩個門檻是程式內的私有常數（`core/src/plane.rs`，不是參數；都與尺度無關，不受物體距離影響）：

- `DEGENERATE_SAMPLE_MAX_SIN = 1e-9`：RANSAC 3 點樣本的兩條邊 `a`、`b` 若 `|a×b| <= 1e-9·|a|·|b|`（兩邊夾角的 sin ≤ 1e-9），視為退化，跳過這次取樣。
- `MIN_INLIER_SPREAD_RATIO = 1e-9`：精修時 inlier 散佈矩陣的特徵值須滿足 λ_mid > 1e-9·λ_max，否則（點近似共線，平面不唯一）→ `Collinear`。

## 適用範圍

在下列基準下，一次只改一項，套用預設門檻後可用的實測格點涵蓋 **0–75°、256–9216 px、0.75–5 m、σ 0–1 mm**。各項的端點不能任意組合。結果只適用於表列的置中實心正方形、相機、平面與雜訊模型，未驗證長條、破洞、遮擋、多平面、離軸或真實感測器。

### 判定與基準

- 每次都要得到有限的 `Fitted` 平面與質心。朝向相機的單位法線與真值用 `atan2(叉積長度, 內積)` 算夾角，須 ≤ 2°，翻面也算錯。質心三維歐氏誤差須 ≤ max(5 mm, 真值質心 z × 0.5%)，近處保留毫米級容差，遠處按深度放寬。
- 有雜訊每格至少 19/20 次同時達標才可用。無雜訊須 1/1。跳過、缺平面、無解或非有限結果都不算通過。錯誤輸出計算實際回傳的平面或質心超差的次數。缺平面時仍檢查質心。
- 640×480，fx=fy=500 px，cx=319.5，cy=239.5。基準為繞 y 軸傾斜 θ=30°、32×32、中心射線深度 Z=1 m、σ=1 mm。每像素令 x=(u−cx)/fx、y=(v−cy)/fy，無噪聲交點為 (x,y,1) × Z/(1+x tan θ)。所有格點均在相機前方。用整個 mask 的 f64 交點平均作真值，與有效點及內點的選擇無關。
- 每格重設 SplitMix64 種子 0–19，以 Box–Muller 按列為每個像素的 z 加獨立高斯雜訊，再轉 f32。逐點深度 0.1–10 m，質心取 `all_valid`。RANSAC 種子 42、200 次、內點距離 0.005 m、內點比至少 0.5、最少 10 點。
- 表中前四列只改一項。其後固定標示的 θ、σ（mm）及 Z（m，省略時為 1），掃描邊長（px）。原始通過次數依格點順序排列。其餘次數為該列套用門檻後的合計，— 表示沒有可用格點。重複出現在不同列的對照格各自計入，並非獨立樣本。

### 代理量與選值

1. 逐點濾除無效深度後至少 256 點。原始 8×8 基準僅 13/20，12×12 在 Z=0.75 m、θ=30°、σ=1.25 mm 僅 14/20，同條件 16×16 達 20/20。面積只在每點都有效時等於點數。
2. 輸出質心 z 限 0.749–5.001 m。16×16、30°、σ=1 mm 在 0.5 m 只有 17/20。以 0.75 與 5 m 為端點，各留 1 mm 給透視與雜訊造成的偏移，Z=5 m 時量到最高 5.000616 m（向上取整）。
3. θ 是真值法線與光軸的銳角。執行期取擬合法線與相機到輸出質心方向的銳角，對單位向量內積取絕對值、限制至 [0,1] 再取 acos。75° 基準量到最高 75.09°，80° 交叉掃描在 ≥256 點時最低約 79.999°。取 79° 排除接近視線平行的平面，即使乾淨場景仍可擬合。
4. 內點到平面的垂距 RMSE 受傾角投影、擬合及內點截斷影響，不能直接當成深度 σ。通過前三項後，σ=1 mm 時最高約 1.076 mm，錯誤平面的最低值約 1.526 mm，故取 1.2 mm。這會保守地捨棄部分原本正確的結果。

共 441 格、7,528 次，原始通過 6,244 次。套用後通過 2,251 次、跳過 5,257 次、缺平面 20 次、錯誤輸出 0 次。原始 92 個失敗格中 91 格全部跳過。剩下 σ=10 mm 那格沒有擬合平面，無角度與 RMSE 可查，點數與質心 z 均在界內。依既有 `PlaneStatus` 保留點雲與質心，20 次質心誤差均小於 0.535 mm。需要平面的使用者仍須檢查平面是否有效。

從根目錄或模組目錄執行 `just scope`，在 Docker 內以 release 模式跑純 Rust 核心 example，寫入模組的 [scope/table.md](scope/table.md) 與 `target/scope/trials.csv`。CSV 依表格列號記錄每次真值視線角、真值 z、代理量、誤差、跳過原因與結果。被跳過的輸入另放寬五項限制重算原始量測。更新表格後同步此節。根目錄 `just test` 在暫存目錄獨立重跑兩次，比對逐次 CSV、版本庫表格及本節表格。

### 實測結果

| 條件 | 實測格點 | 原始通過次數 | 套用後可用格點 | 通過 / 總次數 | 跳過 | 缺平面 | 錯誤輸出 |
|---|---|---|---|---:|---:|---:|---:|
| θ (°) | 0 5 10 15 20 25 30 35 40 45 50 55 60 65 70 75 80 85 | 20 20 20 20 20 20 20 20 20 20 20 20 20 20 20 20 20 20 | 0 5 10 15 20 25 30 35 40 45 50 55 60 65 70 75 | 320 / 360 | 40 | 0 | 0 |
| 面積 (px) | 4 16 36 64 144 256 576 1024 2304 4096 9216 | 0 1 5 13 20 20 20 20 20 20 20 | 256 576 1024 2304 4096 9216 | 120 / 220 | 100 | 0 | 0 |
| Z (m) | 0.3 0.5 0.75 1 1.5 2 3 4 5 | 20 20 20 20 20 20 20 20 20 | 0.75 1 1.5 2 3 4 5 | 140 / 180 | 40 | 0 | 0 |
| σ (mm) | 0 0.25 0.5 1 2 3 4 5 7.5 10 | 1 20 20 20 20 20 19 10 4 0 | 0 0.25 0.5 1 | 61 / 181 | 100 | 20 | 0 |
| 0° × 邊長 (σ=0) | 4 6 8 12 16 24 32 48 64 | 1 1 1 1 1 1 1 1 1 | 16 24 32 48 64 | 5 / 9 | 4 | 0 | 0 |
| 30° × 邊長 (σ=0) | 4 6 8 12 16 24 32 48 64 | 1 1 1 1 1 1 1 1 1 | 16 24 32 48 64 | 5 / 9 | 4 | 0 | 0 |
| 60° × 邊長 (σ=0) | 4 6 8 12 16 24 32 48 64 | 1 1 1 1 1 1 1 1 1 | 16 24 32 48 64 | 5 / 9 | 4 | 0 | 0 |
| 70° × 邊長 (σ=0) | 4 6 8 12 16 24 32 48 64 | 1 1 1 1 1 1 1 1 1 | 16 24 32 48 64 | 5 / 9 | 4 | 0 | 0 |
| 75° × 邊長 (σ=0) | 4 6 8 12 16 24 32 48 64 | 1 1 1 1 1 1 1 1 1 | 16 24 32 48 64 | 5 / 9 | 4 | 0 | 0 |
| 80° × 邊長 (σ=0) | 4 6 8 12 16 24 32 48 64 | 1 1 1 1 1 1 1 1 1 | — | 0 / 9 | 9 | 0 | 0 |
| 85° × 邊長 (σ=0) | 4 6 8 12 16 24 32 48 64 | 1 1 1 1 1 1 1 1 1 | — | 0 / 9 | 9 | 0 | 0 |
| 88° × 邊長 (σ=0) | 4 8 | 1 1 | — | 0 / 2 | 2 | 0 | 0 |
| 89° × 邊長 (σ=0) | 4 8 | 1 1 | — | 0 / 2 | 2 | 0 | 0 |
| 0° × 邊長 (σ=1) | 4 6 8 12 16 24 32 48 64 | 1 6 11 20 20 20 20 20 20 | 16 24 32 48 64 | 100 / 180 | 80 | 0 | 0 |
| 30° × 邊長 (σ=1) | 4 6 8 12 16 24 32 48 64 | 1 5 13 20 20 20 20 20 20 | 16 24 32 48 64 | 100 / 180 | 80 | 0 | 0 |
| 60° × 邊長 (σ=1) | 4 6 8 12 16 24 32 48 64 | 4 15 20 20 20 20 20 20 20 | 16 24 32 48 64 | 100 / 180 | 80 | 0 | 0 |
| 70° × 邊長 (σ=1) | 4 6 8 12 16 24 32 48 64 | 11 20 20 20 20 20 20 20 20 | 16 24 32 48 64 | 100 / 180 | 80 | 0 | 0 |
| 75° × 邊長 (σ=1) | 4 6 8 12 16 24 32 48 64 | 13 20 20 20 20 20 20 20 20 | 16 24 32 48 64 | 100 / 180 | 80 | 0 | 0 |
| 80° × 邊長 (σ=1) | 4 6 8 12 16 24 32 48 64 | 19 20 20 20 20 20 20 20 20 | — | 0 / 180 | 180 | 0 | 0 |
| 85° × 邊長 (σ=1) | 4 6 8 12 16 24 32 48 64 | 20 20 20 20 20 20 20 20 20 | — | 0 / 180 | 180 | 0 | 0 |
| 88° × 邊長 (σ=1) | 4 8 | 20 20 | — | 0 / 40 | 40 | 0 | 0 |
| 89° × 邊長 (σ=1) | 4 8 | 20 20 | — | 0 / 40 | 40 | 0 | 0 |
| 0° × 邊長 (σ=5) | 4 6 8 12 16 24 32 48 64 | 0 0 0 0 1 3 12 18 19 | — | 0 / 180 | 180 | 0 | 0 |
| 30° × 邊長 (σ=5) | 4 6 8 12 16 24 32 48 64 | 0 0 0 0 1 5 10 20 20 | — | 0 / 180 | 180 | 0 | 0 |
| 60° × 邊長 (σ=5) | 4 6 8 12 16 24 32 48 64 | 0 0 0 1 8 20 20 20 20 | — | 0 / 180 | 180 | 0 | 0 |
| 70° × 邊長 (σ=5) | 4 6 8 12 16 24 32 48 64 | 0 0 2 15 20 20 20 20 20 | — | 0 / 180 | 180 | 0 | 0 |
| 75° × 邊長 (σ=5) | 4 6 8 12 16 24 32 48 64 | 0 6 13 20 20 20 20 20 20 | — | 1 / 180 | 179 | 0 | 0 |
| 80° × 邊長 (σ=5) | 4 6 8 12 16 24 32 48 64 | 3 10 15 20 20 20 20 20 20 | — | 0 / 180 | 180 | 0 | 0 |
| 85° × 邊長 (σ=5) | 4 6 8 12 16 24 32 48 64 | 9 19 20 20 20 20 20 20 20 | — | 0 / 180 | 180 | 0 | 0 |
| 88° × 邊長 (σ=5) | 4 8 | 19 20 | — | 0 / 40 | 40 | 0 | 0 |
| 89° × 邊長 (σ=5) | 4 8 | 20 20 | — | 0 / 40 | 40 | 0 | 0 |
| 0° × 邊長 (Z=0.3, σ=1) | 12 16 24 32 | 5 13 20 20 | — | 0 / 80 | 80 | 0 | 0 |
| 30° × 邊長 (Z=0.3, σ=1) | 12 16 24 32 | 2 3 19 20 | — | 0 / 80 | 80 | 0 | 0 |
| 60° × 邊長 (Z=0.3, σ=1) | 12 16 24 32 | 14 19 20 20 | — | 0 / 80 | 80 | 0 | 0 |
| 75° × 邊長 (Z=0.3, σ=1) | 12 16 24 32 | 20 20 20 20 | — | 0 / 80 | 80 | 0 | 0 |
| 0° × 邊長 (Z=0.3, σ=1.25) | 12 16 24 32 | 1 5 19 20 | — | 0 / 80 | 80 | 0 | 0 |
| 30° × 邊長 (Z=0.3, σ=1.25) | 12 16 24 32 | 0 1 14 20 | — | 0 / 80 | 80 | 0 | 0 |
| 60° × 邊長 (Z=0.3, σ=1.25) | 12 16 24 32 | 4 17 20 20 | — | 0 / 80 | 80 | 0 | 0 |
| 75° × 邊長 (Z=0.3, σ=1.25) | 12 16 24 32 | 20 20 20 20 | — | 0 / 80 | 80 | 0 | 0 |
| 0° × 邊長 (Z=0.3, σ=2) | 12 16 24 32 | 0 0 13 19 | — | 0 / 80 | 80 | 0 | 0 |
| 30° × 邊長 (Z=0.3, σ=2) | 12 16 24 32 | 0 0 0 1 | — | 0 / 80 | 80 | 0 | 0 |
| 60° × 邊長 (Z=0.3, σ=2) | 12 16 24 32 | 0 0 19 20 | — | 0 / 80 | 80 | 0 | 0 |
| 75° × 邊長 (Z=0.3, σ=2) | 12 16 24 32 | 17 20 20 20 | — | 0 / 80 | 80 | 0 | 0 |
| 0° × 邊長 (Z=0.5, σ=1) | 12 16 24 32 | 12 19 20 20 | — | 0 / 80 | 80 | 0 | 0 |
| 30° × 邊長 (Z=0.5, σ=1) | 12 16 24 32 | 9 17 20 20 | — | 0 / 80 | 80 | 0 | 0 |
| 60° × 邊長 (Z=0.5, σ=1) | 12 16 24 32 | 20 20 20 20 | — | 0 / 80 | 80 | 0 | 0 |
| 75° × 邊長 (Z=0.5, σ=1) | 12 16 24 32 | 20 20 20 20 | — | 0 / 80 | 80 | 0 | 0 |
| 0° × 邊長 (Z=0.5, σ=1.25) | 12 16 24 32 | 10 17 20 20 | — | 0 / 80 | 80 | 0 | 0 |
| 30° × 邊長 (Z=0.5, σ=1.25) | 12 16 24 32 | 4 13 20 20 | — | 0 / 80 | 80 | 0 | 0 |
| 60° × 邊長 (Z=0.5, σ=1.25) | 12 16 24 32 | 20 20 20 20 | — | 0 / 80 | 80 | 0 | 0 |
| 75° × 邊長 (Z=0.5, σ=1.25) | 12 16 24 32 | 20 20 20 20 | — | 0 / 80 | 80 | 0 | 0 |
| 0° × 邊長 (Z=0.5, σ=2) | 12 16 24 32 | 2 5 19 20 | — | 0 / 80 | 80 | 0 | 0 |
| 30° × 邊長 (Z=0.5, σ=2) | 12 16 24 32 | 0 2 14 20 | — | 0 / 80 | 80 | 0 | 0 |
| 60° × 邊長 (Z=0.5, σ=2) | 12 16 24 32 | 8 19 20 20 | — | 0 / 80 | 80 | 0 | 0 |
| 75° × 邊長 (Z=0.5, σ=2) | 12 16 24 32 | 20 20 20 20 | — | 0 / 80 | 80 | 0 | 0 |
| 0° × 邊長 (Z=0.75, σ=1) | 12 16 24 32 | 19 20 20 20 | 16 24 32 | 60 / 80 | 20 | 0 | 0 |
| 30° × 邊長 (Z=0.75, σ=1) | 12 16 24 32 | 19 20 20 20 | 16 24 32 | 60 / 80 | 20 | 0 | 0 |
| 60° × 邊長 (Z=0.75, σ=1) | 12 16 24 32 | 20 20 20 20 | 16 24 32 | 60 / 80 | 20 | 0 | 0 |
| 75° × 邊長 (Z=0.75, σ=1) | 12 16 24 32 | 20 20 20 20 | 16 24 32 | 60 / 80 | 20 | 0 | 0 |
| 0° × 邊長 (Z=0.75, σ=1.25) | 12 16 24 32 | 17 20 20 20 | — | 2 / 80 | 78 | 0 | 0 |
| 30° × 邊長 (Z=0.75, σ=1.25) | 12 16 24 32 | 14 20 20 20 | 16 24 32 | 60 / 80 | 20 | 0 | 0 |
| 60° × 邊長 (Z=0.75, σ=1.25) | 12 16 24 32 | 20 20 20 20 | 16 24 32 | 60 / 80 | 20 | 0 | 0 |
| 75° × 邊長 (Z=0.75, σ=1.25) | 12 16 24 32 | 20 20 20 20 | 16 24 32 | 60 / 80 | 20 | 0 | 0 |
| 0° × 邊長 (Z=0.75, σ=2) | 12 16 24 32 | 8 15 20 20 | — | 0 / 80 | 80 | 0 | 0 |
| 30° × 邊長 (Z=0.75, σ=2) | 12 16 24 32 | 3 11 20 20 | — | 0 / 80 | 80 | 0 | 0 |
| 60° × 邊長 (Z=0.75, σ=2) | 12 16 24 32 | 19 20 20 20 | 16 24 32 | 60 / 80 | 20 | 0 | 0 |
| 75° × 邊長 (Z=0.75, σ=2) | 12 16 24 32 | 20 20 20 20 | 16 24 32 | 60 / 80 | 20 | 0 | 0 |
| 0° × 邊長 (Z=1, σ=1) | 12 16 24 32 | 20 20 20 20 | 16 24 32 | 60 / 80 | 20 | 0 | 0 |
| 30° × 邊長 (Z=1, σ=1) | 12 16 24 32 | 20 20 20 20 | 16 24 32 | 60 / 80 | 20 | 0 | 0 |
| 60° × 邊長 (Z=1, σ=1) | 12 16 24 32 | 20 20 20 20 | 16 24 32 | 60 / 80 | 20 | 0 | 0 |
| 75° × 邊長 (Z=1, σ=1) | 12 16 24 32 | 20 20 20 20 | 16 24 32 | 60 / 80 | 20 | 0 | 0 |
| 0° × 邊長 (Z=1, σ=1.25) | 12 16 24 32 | 20 20 20 20 | — | 2 / 80 | 78 | 0 | 0 |
| 30° × 邊長 (Z=1, σ=1.25) | 12 16 24 32 | 19 20 20 20 | 16 24 32 | 60 / 80 | 20 | 0 | 0 |
| 60° × 邊長 (Z=1, σ=1.25) | 12 16 24 32 | 20 20 20 20 | 16 24 32 | 60 / 80 | 20 | 0 | 0 |
| 75° × 邊長 (Z=1, σ=1.25) | 12 16 24 32 | 20 20 20 20 | 16 24 32 | 60 / 80 | 20 | 0 | 0 |
| 0° × 邊長 (Z=1, σ=2) | 12 16 24 32 | 12 19 20 20 | — | 0 / 80 | 80 | 0 | 0 |
| 30° × 邊長 (Z=1, σ=2) | 12 16 24 32 | 9 17 20 20 | — | 0 / 80 | 80 | 0 | 0 |
| 60° × 邊長 (Z=1, σ=2) | 12 16 24 32 | 20 20 20 20 | 16 24 32 | 60 / 80 | 20 | 0 | 0 |
| 75° × 邊長 (Z=1, σ=2) | 12 16 24 32 | 20 20 20 20 | 16 24 32 | 60 / 80 | 20 | 0 | 0 |

## 合成範例

在模組目錄執行 `just e2e`。首次執行會建置測試映像並執行 `cargo fetch`。接著在 `--network none --ipc private` 的容器內用 colcon 建置 `mask_geometry_ros`，以 repo 的 launch 檔和 `script/e2e.param.yaml` 啟動 node。client 發布 `Frame` 和 `SegmentationResult` 後送出一次 `StepCommand.ONCE`。

- [input.json](example/input.json) 的 `width`、`height` 是影像寬高。`k` 按列展開 3×3 內參矩陣。`encoding` 為 `16UC1`，`depth_mm` 每列以毫米記錄深度，0 表示無讀值。`instances` 共用 `prompt_name`，每筆含 `instance_id` 和與深度同尺寸的 `mask`（255 選取，0 排除）。
- [expected.json](example/expected.json) 的 `geometries` 依輸出順序列出 `prompt_name`、`instance_id`、`n_points`、`centroid`（x、y、z，公尺）與 `coef`（a、b、c、d）。`abs_tol` 分別指定質心與平面係數各分量的絕對容差，其餘欄位須完全相符。`status` 記錄最終 `state` 和 `detail`。

範例中的 `panel/7` 是距相機 2 公尺的平面，共 256 點。原 4×4 低於最低點數，故擴為 16×16 並調整主點以維持質心與平面係數。`panel/3` 的 8 個像素都沒有有效深度，因此只在 `detail` 記錄跳過原因。輸出逐項列出實際值、預期值、容差與 PASS 或 FAIL，浮點數固定印 6 位小數。colcon 與 launch（含 node 紀錄）的訊息平時不顯示，只在該步驟失敗時完整印出。比對成功且 node 收到 SIGINT 後以 0 結束，才會印出 `E2E PASS`。失敗或逾時會印出 `E2E FAIL` 並以非零結束碼退出。要改用另一組 JSON，可在容器內執行 `script/e2e.sh <範例目錄>`，省略目錄時讀取 `example/`。

## Runtime 映像

`builder` 從 `devel-base` 取得已用 colcon 建好的兩個介面套件，再以 release 模式建置 `mask_geometry_ros`。`runtime` 從 `ros:humble-ros-core` 安裝 `tf2_msgs` 和 `rosbag2_interfaces`，只複製三份 install tree 和 entrypoint。建置時會移除產生的 Rust 原始碼。啟動時，base 的 entrypoint 會載入 `script/entrypoint.sh`，依序設定 ROS、`vision_interfaces`、`pipeline_scheduler_msgs` 和應用程式的環境，可直接執行 `ros2 launch mask_geometry_ros mask_geometry.launch.xml`。

在模組目錄執行 `just runtime-test`。這會建置 `FROM runtime` 的測試映像，加入 Bats 和煙霧測試。下列任一檢查失敗，Docker 建置就會失敗。

- 從 release 建置產生的 `ros-env` 的 `interfaces.rs` 取得套件清單，確認包含兩個自建套件，逐一檢查 `lib<pkg>__rosidl_typesupport_c.so`。
- 對 `lib/mask_geometry_ros/` 下每個 ELF 執行檔跑 `ldd`，列出缺少的函式庫或符號版本。
- 執行 base 的共用煙霧測試，確認兩個 entrypoint 檔案可執行、有 `bash`（映像沒有重現性紀錄，該組檢查會略過）。
- 確認兩個執行檔、launch 和參數檔已安裝，分別以 `ros2 run` 和 `ros2 launch` 啟動，在 60 秒內用 `node_ready` 確認就緒。

## 測試

在本目錄執行；只在 Docker 內跑，映像由本目錄的 `Dockerfile` 建立（ros_node-rs 共用映像 `v0.1.0-rc3-rust-base` ＋ vision_interfaces `v0.1.0`、pipeline_scheduler_msgs `v0.2.0-rc2`、PyYAML／jsonschema、bats）：

```sh
just test   # cargo test --workspace（core＋ros），再跑 test/bats/ 的 node 級測試
just lint   # clippy -D warnings、rustfmt --check、param_no_default.sh
```

映像是 `Dockerfile` 的 `devel-test` stage：`devel-base`（共用映像＋vision_interfaces＋PyYAML／jsonschema）→ `devel` → `devel-test`（從 base 的 test-tools 映像複製 bats）。`TEST_TOOLS_IMAGE` 由 `.base/script/ci/testtools_image.sh` 依 `.base/.version` 算出，並帶 `--build-context base=<repo>/.base`，與 CI 相同。`TEST_TOOLS_IMAGE` 在 Dockerfile 裡沒有預設值，因為 test-tools 的 tag 跟著 base 的版本走。

- `just _run <cmd>`：在測試映像內執行指令（`--ipc private`，`_fetch` 亦同，不依賴 Docker daemon 的預設 IPC），模組目錄掛在 `/work`，經 `script/in_env.sh` 先 source ROS 2 Humble、`/opt/vision_interfaces` 與 `/opt/pipeline_scheduler_msgs`（`setup.bash` 不相容 `set -u`，所以在 `set -u` 之前 source）。rclrs 的 build script 只在 `ROS_DISTRO` 改變時重跑，`AMENT_PREFIX_PATH` 改變時不會；介面套件加入前建置的 `target/` 會留下缺少該套件的連結清單（`ld: cannot find -l<pkg>__rosidl_*`）。因此 `in_env.sh` 把 `AMENT_PREFIX_PATH` 記在 `target/.ament_prefix_path`，值改變時先 `cargo clean -p rclrs -p ros-env`。
- `script/test.sh`：先跑 `cargo test --workspace --no-fail-fast`，再檢查掃描結果並跑 `bats test/bats`，三項都會跑，任一失敗則結束碼非 0。
- workspace 的 `rust-version = "1.85"` 是 rclrs 0.8 的 MSRV，ros_node-rs 映像釘同一版工具鏈。`ros-env` 提供目前 source 的 ROS 安裝所產生的介面 crate（`ros_env::<pkg>`，例如 sensor_msgs、vision_interfaces）。
- `cargo ament-build` 依 `ros/Cargo.toml` 的 `install_to_share` 把 `share/config`、`../schema`、`../launch` 複製到 `share/mask_geometry_ros/`。`ros/share/config/` 只放指向頂層 `config/*.param.yaml` 的 symlink（複製時會跟隨），所以只安裝這些參數檔。
- `test/bats/e2e_client.py`（rclpy）在端到端測試中扮演排程器：
  - `run <node> <sched> <cmd step> <request_id> <scenario> <order> <wait s> [skipped,inputs]`：`StepCommand` 帶 `skipped_inputs`（以逗號分隔，省略時為空清單）；送出 20x18 的 `Frame`（16UC1 深度、內參 K）與同 request_id 的 `SegmentationResult`。
    - scenario：`valid`（1500 mm 牆面，instance 7 為中央 4x4）、`invalid`（全部深度為 0）、`partial`（第 0 列無深度；instance 3 為第 0 列，instance 7 為中央 4x4）、`empty`（沒有 instance）。
    - order：`data-first`、`cmd-first`（ONCE 先送，1 秒後送資料）、`cmd-first-seg-only`／`cmd-first-frame-only`（ONCE 先送，1 秒後只送其中一個輸入）、`cmd-only`（只送指令）、`data-only`（不送指令）。
    - 輸出一行 JSON，列出 `<wait s>` 內收到的 `StepStatus` 與 `ObjectGeometryArray`。
  - `wiring <node fqn> <sched> <step> <port> <topic> <wait s>`：發一則只有一筆的 `Wiring`（transient local），回報 node 是否在 `<topic>` 發布（`{"rewired": true|false}`）。
  - 用法錯誤（子指令或參數個數不對）時印出兩行 usage 到 stderr，結束碼為 2；30 秒內 endpoint 沒有配對上時結束碼也是 2。

CI：repo 的 `main.yaml` 在 matrix 裡以本目錄為 context 建置這個 Dockerfile（amd64、arm64），必要 check `gate` 再跑 repo 根目錄的 `just test`（含本模組的 `just test`）與 `just lint`（含本模組的 `just lint`）。詳見 [repo README〈測試與 CI〉](../../README.md#測試與-ci)。

- 核心測試不需要 ROS，涵蓋：正對平面＋矩形 mask（第一刀）、傾斜平面、反投影公式與順序、無效深度與深度範圍、2 mm 高斯雜訊、20% 離群點（`AllValid` 質心含離群點、`PlaneInliers` 質心排除離群點）、FAILED（參數含 NaN、內參、尺寸、資料長度、沒有有效深度點）、各種 `PlaneStatus`（停用、點太少、單列／單欄共線、零 inlier、inlier 比例不足）與 `PlaneInliers` 退回 `AllValid`、`Fitted` ⇔ `plane.is_some()` 不變式、決定性。
- 外層純函式測試（`ros/tests/`，不啟動 ROS）：參數轉換、深度與 mask 轉換、內參、`ObjectGeometry`（含 NaN 平面、點雲格式）、request 處理與跳過／FAILED 規則、必要輸入被略過（`required_inputs`）、`module.toml` 與參數檔 port 一致、log 等級與限流。
- node 級測試（`test/bats/`）：參數檔通過 schema、schema 限制、程式內無參數預設值、核心不依賴 ROS、目錄與套件結構、colcon 建置與安裝內容、launch 後 `node_ready` 回 0、`-p` 改 topic、缺參數／參數值錯誤時非 0 結束、SIGINT（含 spin 開始前及連續兩次）正常結束並刪除就緒檔、`"format": "finite"` 檢查、前景 `ros2` 呼叫都包在 `timeout --kill-after` 內（原始碼掃描，含掃描器的正反例）；端到端以測試 client 扮演排程器（STARTED→DONE／FAILED、跳過清單、`skipped_inputs`（空、非本步驟 port、略過 frame／segmentation／兩者時 FAILED 且不影響下一個請求）、他步驟指令與無指令資料不處理、接線公告開關）。

## 依賴與待辦

- 排程器整合依賴 pipeline_scheduler **`v0.2.0-rc2`**（git tag 釘住）：`pipeline_scheduler_step`（`ros/Cargo.toml` 的依賴）、`pipeline_scheduler_contract`（測試用，以排程器自己的解析器檢查 `module.toml`）與 ROS 訊息套件 `pipeline_scheduler_msgs`（`Dockerfile` 在 `devel-base` 以 colcon 建置到 `/opt/pipeline_scheduler_msgs`，`script/in_env.sh` source）。升級時三處的 tag 一起改。
- **待辦**：[ros_node-rs#9](https://github.com/ycpss91255-lab/ros_node-rs/issues/9)（`interfaces.repos`）合併後，`vision_interfaces` 與 `pipeline_scheduler_msgs` 改由 `interfaces.repos` 宣告並安裝，移除 `Dockerfile` 裡兩段手動 `git clone`＋`colcon build`，以及 `script/in_env.sh` 對應的 source。

