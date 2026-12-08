# vision_depth

vision 系統的**深度模組集合**。輸入是 mask 加上深度影像，輸出點雲、中心點與擬合平面。架構決策見 [vision_system#1](https://github.com/ycpss91255-lab/vision_system/issues/1)。

## 座標系

- 全部用**相機座標系**，只需要相機內參（D25）。
- 深度鏡頭和彩色鏡頭之間的對齊，由相機驅動（例如 realsense）處理，這裡拿到的已經是對齊好的影像（D28）。
- 相機裝在機器人哪個位置（外參），由機器人的 tf 負責，不屬於這個 repo（D28）。
- 物件本身的資訊（例如尺寸）只能當作輸入資料，不寫死在模組裡（D25）。

## 收錄規則

- 一個模組一個 Dockerfile，放在 `modules/<name>/`。
- **只收小模組**：不使用模型權重、也不依賴深度學習框架的模組（D20、D21）。大模組（例如需要模型）各自開獨立 repo。
- 來源可以是 ROS 官方套件、硬體廠商、主流開源專案或自己寫的模組。第三方 ROS 套件可以先直接使用，之後再把 ROS 部分剝離（D10）。
- 自己寫的模組以 Rust 為主（D8、D31）。核心不綁 ROS，ROS 2 只作為最外層的通訊方式（D9）。
- 每個模組要驗證自己的輸入與輸出，並用一份 TOML 宣告輸入、輸出的名稱和型別（D18、D32）；整個系統的驗證在 `vision_system` 做。
- 模組之間怎麼串接，由 [`pipeline_scheduler`](https://github.com/ycpss91255-lab/pipeline_scheduler) 的 `config.toml` 決定（D2、D14），模組本身不知道上下游是誰。

## 狀態

| 模組 | 用途 | 狀態 |
|---|---|---|
| [`modules/mask_geometry`](modules/mask_geometry/README.md) | mask ＋深度＋內參 → 點雲、中心點、擬合平面（#1） | 純 Rust 核心與 ROS 2 node（`mask_geometry_ros`：參數檔＋schema、launch、`module.toml`、就緒檢查）已完成並有測試（`just test`）；排程器整合（`StepCommand`／`StepStatus`／接線公告）等 pipeline_scheduler#2 |
