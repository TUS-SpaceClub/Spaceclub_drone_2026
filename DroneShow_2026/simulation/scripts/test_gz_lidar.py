import subprocess, sys

print('[GZ-PROBE] Querying gz topic -e -t /lidar -n 1...')
try:
    res = subprocess.run(['gz', 'topic', '-e', '-t', '/lidar', '-n', '1'], capture_output=True, text=True, timeout=10)
    print('[GZ-PROBE] STDOUT:')
    print(res.stdout)
    print('[GZ-PROBE] STDERR:')
    print(res.stderr)
except Exception as e:
    print(f'[GZ-PROBE] Error: {e}')

print('[GZ-PROBE] Listing all gz topics:')
res = subprocess.run(['gz', 'topic', '-l'], capture_output=True, text=True)
print(res.stdout)
