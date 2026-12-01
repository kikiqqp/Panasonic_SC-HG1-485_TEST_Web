---
name: modbus-web-serial-tool
description: Build a single-file HTML Web Serial Modbus RTU monitoring and settings tool for industrial devices (like the A6 and SC-HG1-485 projects), with a Python simulator for hardware-free cross-validation.
---

# Modbus RTU Web Serial 工具開發流程

適用：替 Panasonic 等工業設備（伺服、感測器通訊單元）做「單一 HTML 檔、Web Serial、Modbus RTU」的現場監看與進階設定工具，並寫 Python 模擬器在沒有實機時交叉驗證。範本是 MINAS A6 工具與 SC-HG1-485 工具。

## 寫作規則（每次都要遵守）

* 一律用繁體中文回覆。
* 輸出文字（回覆、程式註解、介面字串、翻譯）不可出現任何破折號（— – ― －）。交付前用 `grep -P '[\x{2014}\x{2013}\x{2015}\x{FF0D}]'` 檢查，結果必須是 0。
* 程式保持簡單、模組化、好維護，不要過度設計。
* 手冊是唯一依據：位址、屬性、範圍、單位都照手冊，不猜。手冊沒寫清楚的地方要在介面上標示「待實機確認」，並在交付時列出。

## 第 0 步：先討論再寫

1. 讀手冊，整理：通訊參數、站號、功能碼、位址換算（例如 0 起算位址 = 4xxxxx − 400001）、32 位元字序（低字組在前或高字組在前）、特殊值（OVER、ALARM 等）、例外碼、「請勿使用」區域。
2. 跟使用者確認需求：可能混接的機型與自動判斷方式、以監看為主或要設定、語言（預設 zh-TW、zh-CN、en、ja）、深淺主題（跟隨系統且可手動）、Yauyih LOGO 與 brandGuard、趨勢圖與 CSV。
3. 「請勿使用」區域的原則：能不碰就不碰，必要時只讀，絕不寫。用白名單在送出前擋掉。

## 專案結構

原始檔放 `web/`，由 `build.py` 依序串接成 `out/<名稱>_Web.html`。檔名數字代表載入順序：

| 檔案 | 內容 |
|---|---|
| 00_head.html | HTML、CSS（深淺兩組 CSS 變數，`html[data-theme="light"]`） |
| 01_i18n_engine.js | 翻譯引擎：t、lx（延遲翻譯，給通訊記錄重新翻譯用）、data-i18n 綁定 |
| 02、03、04_i18n_dict_*.js | `defineTexts([[zhTW, zhCN, en, ja], ...])`，依功能分檔 |
| 10_core.js | 常數、backgroundClock、CRC16、各功能碼 Command 類別、ByteBuffer |
| 20_bus.js | SerialLink、PollScheduler、ModbusBus（單一通訊迴圈） |
| 30_*.js | 設備層：位址表、白名單 assertDocumented、解碼、機型判斷 |
| 35_settings.js | 設定欄位定義（依用途分組、when 條件、單位、範圍） |
| 40、45、47_*_ops.js | 讀寫操作：輪詢、設定讀寫、特殊功能（波形、光軸等） |
| 50、55、57_*_ui.js | 畫面：總覽卡片、趨勢、CSV、診斷、設定抽屜、特殊功能畫面 |
| 60_brand_guard.js | 從 A6 沿用的 brandGuard |

新增 js 檔時，同時更新 `build.py` 的 js_parts 和 `tests/extract_keys.js` 的檔案清單。

## 通訊核心（沿用 A6 架構）

* 單一通訊迴圈，優先權佇列：urgent（插隊）、user、poll。任何時刻只有一個請求在線上。
* ByteBuffer 搭配 waitFor 收封包；回應長度依功能碼計算，位元組數型回應（FC03、FC11）讀到長度欄位再決定。
* CRC16 多項式 0xA001。
* 收到例外回應代表連線仍然正常，不算通訊錯誤。
* 逾時依鮑率計算傳輸時間（transferTimeMs）再加上裕度；輪詢失敗安靜重試，使用者操作失敗要寫記錄。
* 背景分頁計時器會被 Chrome 節流：sleep、ByteBuffer、bus 閒置都改用 backgroundClock（Blob Web Worker 計時器，失敗時退回 setTimeout）。回到前景時在記錄寫出背景期間的輪詢速率。
* 需要「先寫目標站號暫存器再讀寫」的設備（例如 SC-HG1-485 的 03E8h），用 targetLock 加 withTarget 包成不可分割的操作。

## 安全設計（必做）

* **白名單：** 每個讀寫在送出前呼叫 assertDocumented（位址、長度、R/W 屬性、機型）。讀取合併時只合併連續且都有文件的項目。
* **先驗證再送出：** 所有輸入的範圍檢查都在 withTarget 之前完成，被拒絕的寫入不能送出任何封包（包括目標站號寫入）。
* **機型守門：** guardModel 只回傳手動指定，或本次連線自動判斷出來的機型；機型未定時不能讀寫機型專屬區域。
* **寫入流程：** 確認視窗列出「舊值 → 新值」，寫入後讀回比對，不符就停止。初始化之類的操作要確認兩次。
* **外部輸入：** 按下有最短 ON 時間；關閉連線前全部放開。
* **模式型操作**（例如光軸調整模式）：關閉面板、換台、關閉進階模式、關閉連線時都要結束。強制斷線（拔線）送不出去時，記錄警告請使用者到設備上確認。

## 畫面慣例

* 總覽卡片顯示數值、輸出燈、輸入按鈕；進階模式下卡片上有「設定」按鈕，直接開右側抽屜（不另設分頁與下拉選站）。
* 抽屜：上一台、下一台、讀取設定；即時值列；分組用 details/summary 摺疊，標出變更數；欄位有單位後綴、isDirty、isInvalid、when 條件停用並說明原因；底部顯示變更數、放棄、寫入。寬度要避開 LOGO，寬螢幕時把主畫面往左推。
* 趨勢圖用 canvas 環形緩衝；CSV 加 BOM、分塊、上限 200000 列。
* 通訊記錄用 lx 儲存，切換語言時整份重新翻譯。連續讀取類功能的封包只在勾選「顯示輪詢封包」時寫入記錄。
* canvas 畫圖前檢查寬度，摺疊中的分組寬度是 0，展開時再畫；主題切換時重畫。

## 模擬器（Python，`out/<設備>_sim.py`）

* 結構：手冊表格常數、設備模型、ModbusServer（依功能碼計算 request_length 切封包，加上間隔逾時）、SerialRunner、tkinter GUI、CLI。
* CLI 至少要有：--headless、--port、--baud、--parity（N 時用 2 停止位元）、--station、機型組合、--fixed ID=原始值、--special、--set、--crc-error、--no-response、--undocumented exception/silent、--log-frames、--quiet，以及各特殊功能的故障注入（例如 --axis ID=狀態碼）。
* 模擬器也要有白名單，未記載位址回例外或不回應，用來驗證網頁不會碰到。
* 已知陷阱：
  * 32 位元值要在同一個時間點計算並快取，否則兩次讀字組會讀到撕裂的值。
  * 工作執行緒不可讀 tkinter 變數，改用 trace 更新的普通旗標。
  * 有雜訊的快照每次讀都會不同，測試不要逐點比較兩次讀取，改用固定資料直接測解碼函式。

## 測試

全部在 `tests/`：

1. **交叉驗證（xval.js 加 run_xval.py）：** Node vm 載入頁面腳本到「畫面層」之前，假的 Web Serial 埠接 pty master（用 tty.ReadStream，不要用 fs stream，會卡住），Python 在 pty slave 跑模擬器。每個功能一個情境，正常與故障各一，例如 basic、encoding、faults、silent、settings、waveform、waveform_bad。
2. **端對端（e2e_*.py）：** Playwright 開 Chrome，init script 把 navigator.serial 換成 FakePort，經 WebSocket 橋接到 pty。逐步點擊並截圖，最後印出 page errors（必須是空的）。摺疊分組中的元素用 state='attached' 等待。Xvfb 在 :99。
3. **翻譯檢查：** extract_keys.js 收集所有 t()、lx() 和表格裡的字串，check_keys.js 列出缺少的鍵（只看含中日文字元的），結果必須是 0。
4. **破折號檢查** 與 `node --check` 語法檢查。
5. 看截圖：深淺主題、至少一種外語的排版、文字是否被截斷。

每完成一個階段都跑完整回歸，不只跑新情境。

## 已踩過的坑

* closePort 一開始就把 ui.connected 設成 false，之後的收尾函式不能再用 ui.connected 判斷要不要送指令，要由呼叫端明確傳入。
* 關閉連線過程中，畫面重繪會因為「未連線」觸發另一次重設，造成重複動作或錯誤警告；重繪時遇到 ui.closing 直接跳過。
* 測試期望值寫錯也會造成失敗，先確認模擬器與手冊再決定改哪邊。

## 交付

* 用 SendUserFile 送出 HTML、模擬器（有改才送）和一兩張代表性截圖。
* 回覆用繁體中文、不用破折號，簡短說明：完成了什麼、怎麼操作、測試結果、需要實機確認的項目（逐條列出，說明工具上對應的切換或觀察方式）。
* 使用者再提供官方工具手冊等參考資料時，比對畫面呈現方式並跟進，與控制器手冊衝突時以控制器手冊為準並告知差異。
