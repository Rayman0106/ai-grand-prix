# Sources and modifications · 2026-12-21

## Simulation and controllers

This source distribution of AI Grand Prix is based on [StintegyEVO by MoYuSOwO and contributors](https://github.com/MoYuSOwO/stintegy-evo/tree/395ed23e8b2e9df762b24d17834eee3bcc0c2503). See [GNU Affero General Public License v3](LICENSE). It contains the Silverstone simulation subset and local modifications. The upstream revision identifies the working tree base. The competition modifications are included here.

Local changes cover contact resolution, car and simulation state, single-track physics, aero and race modes. The event host adds scoring, pit service, control and replay protocols, review of incidents, Python integration and timing. The two collections under drivers are the event entries for the sprint and feature grids, each accompanied by its local Python SDK. Team names identify entrants in this independent experiment. No endorsement by the named model providers or racing organizations is implied.

## Silverstone circuit and derived samples

- [Circuit provenance and transformations](mods/official/data/circuits/silverstone/circuit.json) · [LGPL-3.0](mods/official/data/circuits/silverstone/LICENSE.LGPL-3.0).
- [TUMFTM racetrack-database, Silverstone](https://github.com/TUMFTM/racetrack-database/blob/2b44832e938e707103a0975ff5677a6be80362c4/tracks/Silverstone.csv), based on [© OpenStreetMap contributors](https://www.openstreetmap.org/copyright). The centreline was smoothed by the Technical University of Munich. The simulation uses a scaled 5,891 m course and resampled widths. The SDK reference track is a derived sampling of the circuit.
- Elevations use SRTM 30 m public-domain data via Open Topo Data, aligned by curvature and smoothed, using the gb-1948 geometry from [bacinger/f1-circuits](https://github.com/bacinger/f1-circuits). [MIT notice](licenses/LICENSE.bacinger-MIT).

The track-specific terms above are retained for the corresponding materials. Model names and marks remain with their respective owners.
