# M11 roadmap
- M11.01 hosted feasibility PASS on exact PR #1 020cd77: CI 46426009434, actual camera/scan/IMU/clock, first official TurtleBot3 moving record 0.963 m in 10.14 sim s; 507 truth, 5072 joints, 2029 IMU, 102 scans, 288 images. Merged dev a31938b. Integrated dev CI pending. Container apt mirrors failed; native runner works.
- M11.02 IN PROGRESS: preliminary manifests and generated maps, 14 structural/evaluator tests passed on staging. Waffle Pi pinned model and first arena route PASS; expand actual recording to all four worlds in PR #2. Other robot assets, routes and bridges pending.
- M11.03 IN PROGRESS: deterministic physical ablation matrix, basic evaluator. Real recorder, replay adapter, fault injector and estimator integration pending.
- M11.04 TODO: every robot on every map, all compatible source masks; 80 recordings/1200 evaluations planned for initial five seeds, not measured.
- M11.05 TODO: faults, paired statistics and performance, RPE, covariance/validity/trust diagnostics.
- M11.06 TODO: owner reviews actual results; no M12 or release automatically.

Exact core dev 6f95b781b6ea9c71e8f0db357ae7f8edc9723d35; ROS dev cd1cf44b2fee76aa106811ba4cdcdac9ed9000f5. Initial source snapshot staging c2da0432008004dfabf6326466d1648c55ff55f7. M10 spatial C++ only; X500 needs proper spatial replay harness.
