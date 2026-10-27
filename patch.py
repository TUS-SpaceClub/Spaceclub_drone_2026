with open("XIAO_MAVLink_Bluetooth.ino", "r", encoding="utf-8") as f:
    code = f.read()

code = code.replace("static const uint32_t COPTER_MODE_ALT_HOLD = 2;", "static const uint32_t COPTER_MODE_ALT_HOLD = 2;\nstatic const uint32_t COPTER_MODE_LOITER = 5;")
code = code.replace("bool fcInGuided() { return fcCustomMode == COPTER_MODE_GUIDED; }", "bool fcInGuided() { return fcCustomMode == COPTER_MODE_GUIDED; }\nbool isHoverMode() { return fcCustomMode == COPTER_MODE_ALT_HOLD || fcCustomMode == COPTER_MODE_LOITER; }")

old_send_alt = "void sendAltHoldMode()\n{\n  sendCommandLong(MAV_CMD_DO_SET_MODE,\n                  (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,\n                  (float)COPTER_MODE_ALT_HOLD);\n}"
new_send_hover = "void sendHoverMode()\n{\n  sendCommandLong(MAV_CMD_DO_SET_MODE,\n                  (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,\n                  (float)COPTER_MODE_LOITER);\n}"
code = code.replace(old_send_alt, new_send_hover)
code = code.replace("sendAltHoldMode();", "sendHoverMode();")
code = code.replace("(fcInGuided() || fcCustomMode == COPTER_MODE_ALT_HOLD)", "(fcInGuided() || isHoverMode())")
code = code.replace("fcCustomMode != COPTER_MODE_ALT_HOLD", "!isHoverMode()")
code = code.replace("fcCustomMode == COPTER_MODE_ALT_HOLD", "isHoverMode()")
code = code.replace("else if (isHoverMode()) modeStr = \"ALT\";", "else if (fcCustomMode == COPTER_MODE_ALT_HOLD) modeStr = \"ALT\";\n      else if (fcCustomMode == COPTER_MODE_LOITER) modeStr = \"LOI\";")

with open("XIAO_MAVLink_Bluetooth.ino", "w", encoding="utf-8") as f:
    f.write(code)
