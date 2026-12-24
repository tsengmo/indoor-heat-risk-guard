# indoor-heat-risk-guard
室內高溫風險守護｜ESP32 + SHT31 溫濕度 + MQTT 長照 AIoT 儀表板：熱指數分級、補水與降溫提醒


## 線上展示

GitHub Pages：https://tsengmo.github.io/indoor-heat-risk-guard/

開啟 `index.html` 調整溫度與濕度滑桿，即時計算熱指數（Heat Index）並顯示安全／留意／警戒／危險四級燈號、建議行動與補水紀錄。

## 為什麼需要

長者對熱的感受較遲鈍，加上節省電費不開冷氣，室內悶熱往往在不知不覺中造成脫水與熱傷害。本專案把溫濕度換算成看得懂的風險燈號，提醒補水與降溫。

## 功能

- SHT31 每分鐘量測溫濕度，Rothfusz 公式計算熱指數
- 四級分級：安全（<27°C）、留意（27–32）、警戒（32–38）、危險（≥38）
- 警戒級語音提醒補水與通風，危險級 MQTT 通知照護者
- 每日補水杯數紀錄（目標 8 杯）
- 情境按鈕快速示範舒適／悶熱／危險

## 硬體建議

ESP32、SHT31 或 BME280 溫濕度感測器、蜂鳴器或語音模組、繼電器（控制電扇／冷氣紅外線發射）。

## MQTT 主題

- `care/room/temperature`：室內溫度
- `care/room/humidity`：相對濕度
- `care/room/heat`：熱指數與風險等級

## 作者與授權

曾默（tsengmo）｜MIT License。本專案為照護輔助示範，不取代醫療專業判斷；疑似中暑請立即就醫。
