import math

# Drone specs
mass = 0.2774 # kg (277.4 g)
g = 9.80665
weight = mass * g # 2.720 N
hover_thrust_total = weight
hover_thrust_per_motor = hover_thrust_total / 4.0 # 0.680 N

# 5.1 inch propeller
diam_inch = 5.1
radius_m = (diam_inch * 0.0254) / 2.0 # 0.06477 m
cp = 0.042 # m (approx 0.65 * radius)
chord = 0.012 # m
blade_area = chord * (radius_m - 0.008) # ~0.00068 m^2
print(f"Weight: {weight:.3f} N, Hover thrust per motor: {hover_thrust_per_motor:.3f} N ({hover_thrust_per_motor/g*1000:.1f} g)")
print(f"5.1 inch prop: radius={radius_m*1000:.1f} mm, cp={cp*1000:.1f} mm, area={blade_area:.6f} m^2")

# Lift equation in gz LiftDrag:
# L = 0.5 * rho * V^2 * area * (cla * a0)
# for 2 blades: Total L = rho * (omega * cp)^2 * area * (cla * a0)
rho = 1.2041
cla = 4.25
a0 = 0.3
cl = cla * a0 # 1.275

# L = rho * cp^2 * area * cl * omega^2
k_lift = rho * (cp**2) * blade_area * cl
print(f"k_lift = {k_lift:.6e} N / (rad/s)^2")

# At hover: L = 0.680 N
omega_hover = math.sqrt(hover_thrust_per_motor / k_lift)
rpm_hover = omega_hover * 60 / (2 * math.pi)
print(f"Hover omega: {omega_hover:.1f} rad/s ({rpm_hover:.0f} RPM)")

# F2203.5 2850KV on 4S (15V): max RPM ~ 24,000 RPM (omega ~ 2500 rad/s)
# Max thrust per motor at 24,000 RPM:
omega_max = 2400.0 # rad/s (~22,900 RPM)
max_thrust_per_motor = k_lift * (omega_max**2)
max_thrust_total = 4 * max_thrust_per_motor
print(f"Max omega: {omega_max:.1f} rad/s -> max thrust per motor: {max_thrust_per_motor:.3f} N ({max_thrust_per_motor/g*1000:.1f} g)")
print(f"Max total thrust: {max_thrust_total:.2f} N (T/W ratio: {max_thrust_total/weight:.2f})")
print(f"Hover throttle fraction: {hover_thrust_total / max_thrust_total:.3f}")
