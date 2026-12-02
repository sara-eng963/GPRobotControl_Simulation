# Host hand-guiding timing and tracking

The original Stage 4F1 synthetic-force fixture and instructions are retained
in [Git history](https://github.com/sara-eng963/GPRobotControl_Simulation/tree/a70d69c573547b122943e0f652654fe019f38c9d/Simulation/Guidance/README_4F1.md).
That fixture and its full-runtime executable have been retired.

For current sustained virtual F/T operation and dropout containment, use the
production runtime regression documented in the
[unified simulation guide](../../docs/UNIFIED_ROBOT_SIMULATION.md):

~~~bash
ctest --test-dir build/robot-simulation \
  -R '^robot_production_virtual_ft_3b_sustained$' --output-on-failure
~~~

The existing offline analyzer remains available for compatible recorded
guidance and timing CSV files:

~~~bash
python3 scripts/analysis/analyze_guidance_4f1.py \
  --guidance /path/to/guidance.csv \
  --timing /path/to/timing.csv \
  --output-dir /path/to/analysis
~~~

The analyzer fixture checks the numerical report on synthetic data.
The current production timing benchmark and availability of every historical
timing span have not been revalidated. Host measurements are not STM32 WCET,
physical sensor latency, actuator tracking or motion authorization.
