# sodala

**Decentralized Visual-Guided Dual-Arm Synchronization** — a CoppeliaSim simulation in
which a UR5 (Robot A) picks and moves a marked object along prescribed motion patterns,
and a Franka Panda (Robot B) tracks it using **camera images only**, with no shared
state between the robots.

➡️ The full project lives in [`robotics_project/`](robotics_project/).

- **Quick start:** [`robotics_project/README.md`](robotics_project/README.md)
- **Technical report:** [`robotics_project/report/report.md`](robotics_project/report/report.md)

```bash
cd robotics_project
pip install -r requirements.txt
python main.py --offline        # runs without CoppeliaSim; generates result plots
pytest tests/ -q                # 57 tests
```
