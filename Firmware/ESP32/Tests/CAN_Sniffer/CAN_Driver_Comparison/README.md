# Independent CAN driver comparison

J6/node 6 only. Two separate ESP-IDF 6.1.1 builds of the same read-only workload, no shared project backend. Normal ACK, single-shot, GPIO21/22, 1 Mbps, 100 ms minimum start spacing, 50 ms observed reply deadline. One statusword upload then up to 222 identical 606#4016100100000000 uploads. No application retries, writes, NMT, SYNC, heartbeat TX, motion or automatic start. Stop at first fault. Same sole controller, same wiring, rated supply, independently torque-inhibited motor and independent cutoff. USB-CAN adapter disconnected. No hotplug. Statusword guard is not proof of physical torque isolation.

From this directory, ESP-IDF PowerShell (close Studio and other COM3 clients):

```powershell
idf.py -B build_modern -DSDKCONFIG=sdkconfig.modern -DDRIVER_VARIANT=modern build
idf.py -B build_modern -DSDKCONFIG=sdkconfig.modern -DDRIVER_VARIANT=modern -p COM3 flash monitor
```

Wait for DRIVER_COMPARE banner, enter r once. Copy all output through END and STATUS; exit monitor Ctrl+]. For legacy:

```powershell
idf.py -B build_legacy -DSDKCONFIG=sdkconfig.legacy -DDRIVER_VARIANT=legacy build
idf.py -B build_legacy -DSDKCONFIG=sdkconfig.legacy -DDRIVER_VARIANT=legacy -p COM3 flash monitor
```

Same procedure. Do not repeat until pass or change motor settings. Modern errors report public flags; legacy reports generic bus error/alerts and counters, not ACK subtype. Modern RX timestamps are ISR observation; legacy RX timestamps are task dequeue, not directly comparable wire latency. Modern automatic timing and legacy 1 Mbps macro may differ in sample point; a difference is a lead, not proof of driver defect. Builds not yet compiled on target SDK or bench validated. PASS screens read-only transport only, not motion qualification.