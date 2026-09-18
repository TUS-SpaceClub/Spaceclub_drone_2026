"""Local GUI smoke test: synthetic telemetry, no BLE scan or flight command."""
import time
from dataclasses import replace
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drone_gcs_ble import ModernDroneGCS
from telemetry_protocol import parse_snapshot

app = ModernDroneGCS()
app.withdraw()
sample = parse_snapshot('1000,0,0,0,1,2,1,0,1,ALT,0,100,NONE,1,1,1,1,CIRCLE,IDLE,1,1,2,1,0,0,123,ACCEPTED')
app.post('connected')
app.post('snapshot', (sample, time.monotonic()))
app.process_events()
assert app.btn_circle.cget('state') == 'normal'
app.post('snapshot', (replace(sample, state=4, mode='GUI'), time.monotonic()))
app.process_events()
assert app.btn_circle.cget('state') == 'disabled'
app.last_rx_time = time.monotonic()-2
app.process_events()
assert 'STALE' in app.lbl_status.cget('text')
app.apply_snapshot(replace(sample, armed=0, sensors_ready=0), time.monotonic())
app.apply_snapshot(replace(sample, armed=1, sensors_ready=0, x=5), time.monotonic())
app.apply_snapshot(replace(sample, armed=1, sensors_ready=1, x=5), time.monotonic())
assert app.pos_x_offset == 5 and app.baseline_kind == 'ARM_TRANSITION'
app.update_idletasks()
print('GUI synthetic telemetry, CSV, active-state lock and stale-state tests passed')
app.on_close()
app.ble_thread.join(timeout=3)
assert not app.ble_thread.is_alive()
