with open("XIAO_MAVLink_Bluetooth.ino", "r", encoding="utf-8") as f:
    code = f.read()

# Add COPTER_MODE_FLOWHOLD
code = code.replace("static const uint32_t COPTER_MODE_LOITER = 5;", "static const uint32_t COPTER_MODE_LOITER = 5;\nstatic const uint32_t COPTER_MODE_FLOWHOLD = 22;")

# Update isHoverMode to include FLOWHOLD
code = code.replace("bool isHoverMode() { return fcCustomMode == COPTER_MODE_ALT_HOLD || fcCustomMode == COPTER_MODE_LOITER; }", "bool isHoverMode() { return fcCustomMode == COPTER_MODE_ALT_HOLD || fcCustomMode == COPTER_MODE_LOITER || fcCustomMode == COPTER_MODE_FLOWHOLD; }")

# Update sendHoverMode to request FLOWHOLD instead of LOITER
code = code.replace("sendCommandLong(MAV_CMD_DO_SET_MODE,\n                  (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,\n                  (float)COPTER_MODE_LOITER);", "sendCommandLong(MAV_CMD_DO_SET_MODE,\n                  (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,\n                  (float)COPTER_MODE_FLOWHOLD);")

# Update CSV logging string
code = code.replace("else if (fcCustomMode == COPTER_MODE_LOITER) modeStr = \"LOI\";", "else if (fcCustomMode == COPTER_MODE_LOITER) modeStr = \"LOI\";\n      else if (fcCustomMode == COPTER_MODE_FLOWHOLD) modeStr = \"FLW\";")

with open("XIAO_MAVLink_Bluetooth.ino", "w", encoding="utf-8") as f:
    f.write(code)
