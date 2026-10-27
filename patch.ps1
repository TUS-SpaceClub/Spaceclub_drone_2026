$file = 'XIAO_MAVLink_Bluetooth.ino'
$content = Get-Content $file -Raw

$content = $content -replace 'static const uint32_t COPTER_MODE_ALT_HOLD = 2;', "static const uint32_t COPTER_MODE_ALT_HOLD = 2;`nstatic const uint32_t COPTER_MODE_LOITER = 5;"

$content = $content -replace 'bool fcInGuided\(\) \{ return fcCustomMode == COPTER_MODE_GUIDED; \}', "bool fcInGuided() { return fcCustomMode == COPTER_MODE_GUIDED; }`nbool isHoverMode() { return fcCustomMode == COPTER_MODE_ALT_HOLD || fcCustomMode == COPTER_MODE_LOITER; }"

$content = $content -replace 'void sendAltHoldMode\(\)\s*\{\s*sendCommandLong\(MAV_CMD_DO_SET_MODE,\s*\(float\)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,\s*\(float\)COPTER_MODE_ALT_HOLD\);\s*\}', "void sendHoverMode()`n{`n  sendCommandLong(MAV_CMD_DO_SET_MODE, (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, (float)COPTER_MODE_LOITER);`n}"

$content = $content -replace 'sendAltHoldMode\(\);', "sendHoverMode();"

$content = $content -replace '\(fcInGuided\(\) \|\| fcCustomMode == COPTER_MODE_ALT_HOLD\)', "(fcInGuided() || isHoverMode())"

$content = $content -replace 'fcCustomMode != COPTER_MODE_ALT_HOLD', "!isHoverMode()"

$content = $content -replace 'fcCustomMode == COPTER_MODE_ALT_HOLD', "isHoverMode()"

$content = $content -replace 'else if \(isHoverMode\(\)\) modeStr = "ALT";', "else if (fcCustomMode == COPTER_MODE_ALT_HOLD) modeStr = "ALT";`n      else if (fcCustomMode == COPTER_MODE_LOITER) modeStr = "LOI";"

Set-Content -Path $file -Value $content
