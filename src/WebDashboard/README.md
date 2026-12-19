# WebDashboard

The ESP32 serves embedded HTML, CSS, and JavaScript. `GET /api/snapshot` marks a snapshot stale after 400 ms. Each `stages` entry provides the ID, name, XYZ values, timestamp, sample count, validity, state, reason, and continuity counter. The chart uses continuity to break lines across gaps. Invalid values are JSON null.

`POST /api/control` returns 202 and an ID when the command is queued. `GET /api/command?id=…` reports queued, applied, rejected, or expired status with its reason. The firmware keeps the 16 most recent receipts.

The browser polls at about 8 Hz and retains up to 960 chart frames for all stages. Pause and Clear affect only the current tab. Accuracy Test shows sample counts and metrics for a fixed stage and preserves the completed capture metadata for JSON download.

The default comparison mode is Relative when a baseline is available and Absolute otherwise. The API accepts `reference-start X Y seconds Z [auto|absolute|relative] [originRoll originPitch]`. Use `nan` for an unavailable reference axis and `auto` for Z when independent geometry is available. For example, `reference-start 0.5 0 60 auto relative -1.5 25` supplies TOPCON origin roll −1.5° and pitch 25°. Use `reference-no-angle 30|60 [mode]` for stability statistics.

`baseline` or `baseline-accel` returns a receipt when capture starts. Check `baselineCapture` in the snapshot for completion. `baseline-cancel` cancels the in-progress capture. Accuracy JSON includes the fixed comparison mode, baseline details, and each stage's sample counts.
