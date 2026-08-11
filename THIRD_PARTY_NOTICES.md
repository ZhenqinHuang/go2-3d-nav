# Third-party notices

This repository does not declare one top-level license and is currently source-available, not licensed as one unified open-source work. Component license declarations come from their package metadata or the explicit license files named below; a package metadata field is not a substitute for a complete license text.

## Pinned external repositories

| Component | Version | License | Distribution model |
|---|---|---|---|
| KISS-Matcher | `669fe866b1c612daa3702292571c25dc1bc61c86` | MIT | fetched with `vcs import`; not vendored |
| small_gicp | `8a2d3734f699c042db74ae61d295b0b928163526` | MIT | fetched with `vcs import`; not vendored |
| SCAN-Planner ROS 2 fork | `103bce48bd9de783511d20e286c5e6299b79e47a` | Apache-2.0 | fetched with `vcs import`; Foxy patches kept under `compat/` |
| PCT Planner | `35cd73fd82bcd51bc538429294af7646b2a09815` | GPLv2 plus upstream NOTICE | fetched separately for offline research validation |

See `docs/third_party/go2-3d-navigation.md` for the project-specific use and redistribution boundary.

## Vendored nlohmann/json headers

`src/Go2_nav2/include/nlohmann/` contains nlohmann/json 3.11.2 headers, Copyright © 2013-2022 Niels Lohmann, distributed under the MIT License. The license text is stored next to the headers in `src/Go2_nav2/include/nlohmann/LICENSE.MIT`.

Before redistributing a binary or source bundle, inspect every package's license metadata and include the corresponding upstream NOTICE/LICENSE files. Publication of this repository alone does not grant rights beyond those licenses.
