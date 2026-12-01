# SC-HG1-485 Web Monitor

Panasonic SC-HG1-485 RS-485 通訊單元的網頁監看與設定工具。單一 HTML 檔，透過瀏覽器的 Web Serial API 以 Modbus RTU 通訊，不需安裝任何軟體。

可連接 HG-S（接觸式）與 HG-T（透過型）數位位移感測器，最多 15 台，可混接。

## 功能

* 即時顯示各台測量值、判定輸出（HIGH / GO / LOW）與外部輸入操作
* 自動判斷 HG-S 或 HG-T，也可手動指定
* 趨勢圖與 CSV 記錄
* 進階模式：讀寫設定值、教導、校準、存儲體、初始化
* HG-T 受光波形顯示、光軸調整與基準波形登錄
* 通訊記錄與診斷（Modbus 診斷計數器、機型代碼）
* 介面支援繁體中文、简体中文、English、日本語
* 深色與淺色主題，預設跟隨系統

## 使用環境

* Chrome 或 Edge（桌面版，支援 Web Serial API）
* USB 轉 RS-485 轉換器

## 使用方式

1. 用 Chrome 或 Edge 開啟 `SC-HG1-485_Web.html`
2. 設定鮑率、同位元、站號，與 SC-HG1-485 一致（預設 19200 bps、Even）
3. 按「Select Port」選擇序列埠，再按「Open Port」

需要修改設定時，勾選「進階模式」，再按各台卡片上的「設定」。

## 模擬器

`hg_sim.py` 可在沒有實機時模擬 SC-HG1-485 與連接的感測器，搭配 com0com 等虛擬序列埠使用。

```
python hg_sim.py --port COM11 --models SSTT
```

不加 `--headless` 時會開啟 GUI，可即時調整測量值與各種狀態。其他參數請執行 `python hg_sim.py --help`。需要 Python 3 與 pyserial。

## 注意事項

* 寫入設定前請先確認內容，建議先在模擬器上熟悉操作。
* 部分功能（例如 HG-T 受光波形的位元組順序）手冊未明確說明，尚待實機確認，介面上有切換選項。
* 本專案與 Panasonic 無關，非官方工具。產品名稱為各公司的商標。

## 授權

本專案以 [MIT License](LICENSE) 授權。
