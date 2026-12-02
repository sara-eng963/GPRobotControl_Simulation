"""A failure must be the real duplicate-timestamp gate rejection, not a crash."""
import subprocess
import sys

result = subprocess.run([sys.argv[1], '--legacy'], capture_output=True, text=True, timeout=10)
assert result.returncode == 1, (result.returncode, result.stdout, result.stderr)
assert 'duplicate_rejections=1' in result.stdout, result.stdout
print(result.stdout, end='')
print('PASS: unchanged real-kernel DelayUntil catch-up reproduces gate rejection')
