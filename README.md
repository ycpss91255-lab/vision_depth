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
| [`modules/mask_geometry`](modules/mask_geometry/README.md) | mask ＋深度＋內參 → 點雲、中心點、擬合平面（#1） | 純 Rust 核心與 ROS 2 node（`mask_geometry_ros`：參數檔＋schema、launch、`module.toml`、就緒檢查）已完成並有測試（`just test`）；由 pipeline_scheduler 指揮（`StepCommand`／`StepStatus`／接線公告，依賴 pipeline_scheduler `v0.2.0-rc2`） |

## 測試與 CI

所有建置與測試都在 Docker 內跑。在 repo 根目錄：

```sh
just test   # tests/ci/ci_workflow_test.py（CI 設定的靜態檢查）、tests/lint 的 bats，再跑每個模組的 just test
just lint   # 每個模組的 just lint（clippy、rustfmt、程式內無參數預設值），再跑禁止註解檢查
just e2e    # 逐一執行每個模組的合成範例
```

另可執行 `just -f modules/mask_geometry/justfile runtime-test`，在 ROS 2 Humble 精簡映像內檢查介面函式庫、ELF 動態連結及 node 就緒狀態。CI 的 build-worker 會建置這個 target，本機 `just test` 省去這次 release 建置。

`just e2e` 會自動準備測試映像與 Cargo 相依套件，再於隔離的容器中建置並啟動 ROS 2 node。[mask_geometry 範例](modules/mask_geometry/example/) 的 `input.json` 包含影像尺寸、相機內參 K、毫米深度矩陣與各物體的 mask。`expected.json` 列出保留物體的點數、質心、平面係數、浮點絕對容差，以及最終狀態與跳過原因。逐項比對和 node 關閉都成功時，最後一行為 `E2E PASS`。比對失敗、逾時或 node 異常結束時，指令以非零結束碼退出。

`tests/ci/ci_workflow_test.py`（`python3 -I tests/ci/ci_workflow_test.py`，在 repo 根目錄執行，需要 PyYAML）逐項印出 PASS／FAIL，任一項失敗則結束碼為 1。檢查項目：
- `main.yaml` 的觸發條件、`merge-group-trust`、`build` matrix 與 build-worker 參數、`gate` 的名稱、`if: always()`、`needs` 和步驟；
- 舊的 `gate.yml` 已移除，`.base/.version` 的版本正確；
- `setup.toml` 的 image rules 依序是 `@basename`、`prefix:docker_`、`suffix:_ws`，沒有 `string:` 規則；
- 根目錄 `justfile` 的 `test`、`lint`、`e2e` 會跑每個 `modules/*/justfile`。檢查時用 stub 取代 `just`、`docker`，在系統暫存目錄的複本加一個探針模組實際執行 recipe，所以手寫的模組清單會漏掉探針；
- 每個模組 Dockerfile 的 stage 結構、基底映像、模組內的 `COPY` 來源，以及 mask_geometry 的 runtime 基底與建置參數。

### 禁止註解

程式碼不寫註解，說明放在 commit 訊息與 README。`just lint` 的 `lint-comments` 以 `script/lint/no_comments.sh` 掃描 git 追蹤的檔案（`.base/` 除外），依副檔名判斷語言：
- Rust 的 `//`、`/* */`；
- shell／bats／bash、yaml、toml、python、justfile、Dockerfile 的 `#`；
- XML 的 `<!-- -->`。

字串內的符號不算註解。保留：
- 第一行的 shebang，以及 justfile recipe 主體第一行縮排的 `#!`（shebang recipe）；
- Dockerfile 開頭的 `# syntax=`／`# escape=`／`# check=`；
- 以 SPDX 開頭的授權註解（`#`、`//`、`/*`、`<!--` 後面只隔空白就是 `SPDX-License-Identifier:`）；
- bats 的 `# bats test_tags=`／`# bats file_tags=`。

結束碼：0 沒有註解；1 有註解（列出 `<file>:<line>: <註解>`）；2 檔案清單為空、檔案不存在或掃描失敗。`lint-comments` 先取得 `git ls-files` 的結果，git 失敗時 recipe 直接失敗，不會以空清單誤報通過。

python 的 docstring 同樣不寫，但這個檢查不會抓。工具指示註解也已清除：`# shellcheck disable=...` 與 Rust 的 `// SAFETY:` 目前沒有任何工具讀取（repo 沒有跑 shellcheck，clippy 也沒開 `undocumented_unsafe_blocks`）。日後若加入會讀它們的工具，要先調整這份規則。

CI 是 ros_node-rs 範本的 CI，改成「一個 repo 多個模組」的形式（`.github/workflows/main.yaml`）：

| job | 做什麼 |
|---|---|
| `merge-group-trust` | 告訴 build-worker merge queue 的 group 可信（只有 maintainer 能把 PR 放進 queue），讓 merge queue 上也會建置 |
| `build`（matrix，每個模組一份） | 呼叫 base 的 `build-worker.yaml`（版本與 `.base/.version` 相同）：`context_path: modules/<模組>`、`image_name: <模組>`，在 amd64、arm64 上建置模組 Dockerfile 的 `devel-test` 與 `devel` stage（有 `runtime`／`runtime-test` 時也建置）；不推送映像 |
| `gate` | **唯一的必要 check**，名稱就是 `gate`：不是 matrix、也不是 reusable workflow 呼叫（否則 check 名會變成 `gate (...)`／`gate / ...`）。`if: always()`，所以建置失敗、被取消或被跳過時 `gate` 會回報失敗，不會因為被跳過而被當成通過。它先確認 `needs` 的每個 job 都是 `success`，再跑根目錄的 `just test` 和 `just lint` |

`merge-group-trust` 是 build-worker 的 `merge_group_same_repo` 唯一的來源。merge_group 事件的 payload 沒有 head repository，worker 的 fork 防護在 merge queue 上會跳過建置，除非呼叫端傳入 `'true'`（base#1587；該輸入預設 `'false'`）。只有 maintainer 能把 PR 放進 merge queue，所以 queue 裡的 group 可信。等 base#2592 在 `.base/dist/` 提供 `merge_group_trust.sh` 後，這個 job 的內容改成呼叫該檢查。`build` 只建置、不推送映像，所以呼叫時權限只給 `contents: read`。

### setup.toml

- image rules 依 base 範本順序為 `@basename`、`prefix:docker_`、`suffix:_ws`，不用 `string:` 固定名稱。固定名稱會讓主 checkout 與所有 worktree 共用同一個本機映像名稱，平行執行時互相覆蓋。`@basename` 取目錄名：主 checkout 與 CI 的目錄名就是 repo 名 `vision_depth`，每個 worktree 則依自己的目錄名得到各自的映像。
- 本 repo 不建議用 base 的 `prune.sh --worktree-orphans`：它只在 `<workspace>/worktree/` 找 worktree，不在那裡的 worktree 即使還在用，它的映像也會被列為遺留。移除 worktree 後，以 `docker images '*/vision_depth-*'` 列出名稱開頭為 `vision_depth-` 的映像（base 腳本的映像名稱是 `<user>/<名稱>`），確認後再 `docker rmi`。
- `["stage:devel-test"]` 設 `"network.ipc" = "private"`（沿用 ros_node-rs `v0.1.0-rc3` 設定）：測試容器的 Fast DDS 共享記憶體檔留在容器自己的 `/dev/shm`，不寫進主機，也不和主機或其他容器的 DDS 參與者經共享記憶體互通。devel 服務維持 `[network]` 的 `ipc = "host"`。模組 `justfile` 的 `docker run` 另外明確帶 `--ipc private`。
- 模組建立在 ros_node-rs 共用映像（ROS 2 Humble＋Rust）上。`[[build.args]]` 的 `BASE_IMAGE` 必須與每個模組 Dockerfile 的 `ARG BASE_IMAGE` 預設值相同，因為 base 的 build-worker 不讀這個檔案。固定 `v0.1.0-rc3-rust-base` 可避免上游 main 更新時連帶更換建置環境。
- `RUNTIME_IMAGE` 與開發映像使用相同的 ROS 版本。Dockerfile、`setup.toml` 和 `main.yaml` 的 `build_args` 都指定 `ros:humble-ros-core`。

### build_contexts `base=.base`

worker 以模組目錄當 build context，repo 根目錄的 `.base/` 不在 context 裡。`main.yaml` 用 `build_contexts: base=.base`（路徑相對 repo 根目錄）把 `.base/` 傳成具名 context `base`，模組 Dockerfile 要用 base 的檔案時寫 `COPY --from=base ...`。模組的 `justfile` 本機建置時也帶同樣的 `--build-context base=...`，所以本機和 CI 的建置方式一致。`TEST_TOOLS_IMAGE`（bats 等工具的映像）由 `.base/script/ci/testtools_image.sh` 依 `.base/.version` 算出，本機與 worker 一樣。

`.base/` 是 base 的 subtree（vendored），不要直接改；升級時整份重新匯入。模組的 `justfile` 以目錄路徑呼叫 base 腳本，不從模組目錄呼叫依賴 `git rev-parse --show-toplevel` 的 base 指令（在這裡會指到 repo 根目錄）。

### 新增模組

1. 建立 `modules/<name>/`，帶完整的 node 和 `Dockerfile`：stage `devel`、`devel-test`（`FROM devel`）、`ARG TEST_TOOLS_IMAGE` 加 `FROM ${TEST_TOOLS_IMAGE}`，以 `ghcr.io/ycpss91255-lab/ros_node-rs:v0.1.0-rc3-rust-base` 為基底；`runtime`／`runtime-test` 要嘛都有、要嘛都沒有。`COPY` 的來源（不含 `--from`）必須在模組目錄內。
2. 在 `.github/workflows/main.yaml` 的 `build.strategy.matrix.module` 加上 `<name>`。`tests/ci/ci_workflow_test.py` 會比對這份清單和 `modules/*/Dockerfile`，漏加或多加都會失敗。
3. 在 `modules/<name>/justfile` 必須提供 `test` 與 `lint` recipe，不必改根目錄 `justfile`：根目錄 `just test`／`just lint` 會逐一執行每個 `modules/*/justfile` 的同名 recipe，自動包含新模組。`tests/ci/ci_workflow_test.py` 會在暫存副本中加入一個探針模組檢查這件事，根目錄 recipe 若改成逐一列出模組名稱就會失敗。漏了 `modules/<name>/justfile` 目前沒有測試會發現。

