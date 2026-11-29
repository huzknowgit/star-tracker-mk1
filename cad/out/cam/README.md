# CAM-ready models: Tracker Mk1 box (M01–M07c)

Import these into Fusion and program them in the Manufacture workspace. Fits are modelled at mid-tolerance and threads at their cut sizes. Each part sits in its own machining frame.

**How to make each part** (setups, tools, feeds, Fusion simulation, PathPilot checks): [docs/machining.md](../../../docs/machining.md)

- One STEP per part, plus `Tracker_Mk1_CAM_all.step` with all 11 parts in a row.
- Built by `cad/cam_models.py`; checked against the design by `cad/tests/test_cam_models.py`.
- M07a and M07c are the same part: make two.
