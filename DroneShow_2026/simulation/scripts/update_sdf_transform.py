import os

def update():
    paths = [
        r"\\wsl$\Ubuntu-Sim\home\ymori\ntm_drone_sim\models\ntm_drone\model.sdf",
        r"C:\Users\ymori\Box\宇宙クラブ\ドローン\Spaceclub_drone_show\DroneShow_2026\simulation\models\ntm_drone\model.sdf"
    ]
    old_str = '<gazeboXYZToNED degrees="true">0 0 0 180 0 90</gazeboXYZToNED>'
    new_str = '<gazeboXYZToNED degrees="true">0 0 0 180 0 0</gazeboXYZToNED>'

    for p in paths:
        if os.path.exists(p):
            with open(p, "r", encoding="utf-8") as f:
                content = f.read()
            if old_str in content:
                content = content.replace(old_str, new_str)
                with open(p, "w", encoding="utf-8") as f:
                    f.write(content)
                print(f"[OK] Replaced in {p}")
            elif new_str in content:
                print(f"[ALREADY UPDATED] {p}")
            else:
                print(f"[WARN] Target string not found in {p}")

if __name__ == "__main__":
    update()
