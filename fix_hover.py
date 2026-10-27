with open("XIAO_MAVLink_Bluetooth.ino", "r", encoding="utf-8") as f:
    code = f.read()

code = code.replace("bool isHoverMode() { return isHoverMode() || fcCustomMode == COPTER_MODE_LOITER; }", "bool isHoverMode() { return fcCustomMode == COPTER_MODE_ALT_HOLD || fcCustomMode == COPTER_MODE_LOITER; }")

with open("XIAO_MAVLink_Bluetooth.ino", "w", encoding="utf-8") as f:
    f.write(code)
