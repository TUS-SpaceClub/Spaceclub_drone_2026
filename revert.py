import re

with open("C:/Users/ymori/Box/宇宙クラブ/ドローン/XIAO_MAVLink_Bluetooth/XIAO_MAVLink_Bluetooth.ino", "r", encoding="utf-8") as f:
    content = f.read()

content = content.replace("COPTER_MODE_FLOWHOLD);", "COPTER_MODE_ALT_HOLD);")

with open("C:/Users/ymori/Box/宇宙クラブ/ドローン/XIAO_MAVLink_Bluetooth/XIAO_MAVLink_Bluetooth.ino", "w", encoding="utf-8") as f:
    f.write(content)
