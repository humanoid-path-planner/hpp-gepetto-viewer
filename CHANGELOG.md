# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/).

## [Unreleased]

- [package.xml] hpp-python is a build dependency
- [viser] Make meshes over 20000 triangles clickable only on demand
- [viser] Turn shadows off by default, add a Show Shadows toggle
- [viser] Skip hidden frames when updating frame poses
- [rviz] Import pyhpp_plot only when launching the graph viewer
- [viser] Compare and customize trajectories from multiple paths
- Reorganize viser UI to simplify frame handling and separate features
- Viser tree

## [9.0.2] - 2026-07-24



## [9.0.0] - 2026-07-13



## [7.0.0] - 2026-03-06



## [6.1.0] - 2025-10-23



## [6.0.0] - 2024-12-07

No changes


## [5.2.0] - 2024-10-09

Changes in v5.2.0:
- nix: move package to nixpkgs
- ci: use https
- setup mergify


## [5.1.0] - 2024-07-02

Changes in v5.1.0:
- Nix: initial support
- updated tooling


## [5.0.0] - 2024-03-31

Changes in v5.0.0:
- update packaging
- update tooling

## [4.15.1] - 2023-01-20



## [4.14.0] - 2022-11-02



## [4.13.0] - 2022-05-31



## [4.12.0] - 2021-10-06



## [4.11.0] - 2021-05-04

Changes in v4.11.0:
- Raise error when using old API
- Add PathGraphWidget
- Add loadEnvironmentModelFromString
- Update callback API

## [4.10.1] - 2020-09-24

Changes since v4.9.0:
* Add package.xml

## [4.10.0] - 2020-08-17



## [4.9.0] - 2020-04-29

Changes in v4.9.0:
- Fix passing of argument ghost in manipulation.Viewer constructor.
- Use ghost viewer from gepetto-viewer
- Add loadRobotModelFromString and loadPolyhedronObstacleModel
- Remove light source when loading collada meshes.
- Modify the way urdf and srdf files are handled
- CMake Exports


## [4.8.0] - 2019-11-28

Changes since v4.7.0:
- update CMake

## [4.7.0] - 2019-10-04

Changes since v4.6.1:
- Python 3
- Fix installation with client only GUI.


## [4.5.0] - 2019-04-25

Changes since v4.4.0:
- Get ros path from robot + misc.


## [4.3.1] - 2019-02-05

Fix 4.3 on 18.04 by updating the cmake module

## [4.3.0] - 2019-01-31

- fix in roadmap display + kinodynamic
- [CI] add .gitlab-ci.yml & badges


## [4.2.0] - 2018-10-11

Changes since v4.1:
- Remove PathPlayerGui and update graphs of paths.

[Unreleased]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v9.0.2...HEAD
[9.0.2]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v9.0.0...v9.0.2
[9.0.0]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v7.0.0...v9.0.0
[7.0.0]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v6.1.0...v7.0.0
[6.1.0]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v6.0.0...v6.1.0
[6.0.0]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v5.2.0...v6.0.0
[5.2.0]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v5.1.0...v5.2.0
[5.1.0]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v5.0.0...v5.1.0
[5.0.0]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v4.15.1...v5.0.0
[4.15.1]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v4.14.0...v4.15.1
[4.14.0]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v4.13.0...v4.14.0
[4.13.0]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v4.12.0...v4.13.0
[4.12.0]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v4.11.0...v4.12.0
[4.11.0]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v4.10.1...v4.11.0
[4.10.1]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v4.10.0...v4.10.1
[4.10.0]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v4.9.0...v4.10.0
[4.9.0]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v4.8.0...v4.9.0
[4.8.0]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v4.7.0...v4.8.0
[4.7.0]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v4.5.0...v4.7.0
[4.5.0]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v4.3.1...v4.5.0
[4.3.1]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v4.3.0...v4.3.1
[4.3.0]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/compare/v4.2.0...v4.3.0
[4.2.0]: https://github.com/humanoid-path-planner/hpp-gepetto-viewer/releases/tag/v4.2.0
