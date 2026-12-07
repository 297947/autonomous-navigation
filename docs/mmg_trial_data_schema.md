# Target-vessel MMG maneuvering-trial data schema

## 1. Purpose and scope

This schema defines the normalized input format for one target-vessel straight, turning-circle or zig-zag trial. It is a data-intake contract for later identification and validation work. It does not define the MMG identification objective, estimate hydrodynamic derivatives, or certify a physical model.

Keep original source files immutable. Normalized files are derived working copies and must retain channel-level source locators, processing methods and uncertainty notes.

## 2. Canonical CSV

One file contains one continuous maneuver under one fixed vessel/loading/test condition. UTF-8 CSV with a header row is required. Columns and units are fixed:

| Column | Unit | Definition |
|---|---|---|
| time_s | s | Time from the trial's declared time origin; strictly increasing |
| x_east_m | m | East position in the local ENU frame |
| y_north_m | m | North position in the local ENU frame |
| heading_enu_rad | rad | Heading CCW from East; unwrap before export |
| surge_mps | m/s | Body-fixed surge velocity, forward-positive |
| sway_mps | m/s | Body-fixed sway velocity, port-positive |
| yaw_rate_radps | rad/s | Yaw rate, CCW-positive |
| rudder_angle_rad | rad | Actual measured rudder angle, with sign mapped to project ENU convention |
| propeller_rps | rev/s | Actual measured propeller shaft rate; record ahead/astern sign convention in the manifest |

All nine channels must contain finite numeric values at every row. Do not fill missing channels with zero, interpolate across long gaps without recording the method, or substitute commanded rudder/rpm for measured actuator response without labelling it.

If GNSS gives ground velocity rather than body surge/sway, convert using the synchronized heading and record the conversion, current assumptions and uncertainty. If sway is not directly measured, any estimate must be explicitly identified as estimated, with method and uncertainty. The validator cannot infer these channels.

## 3. JSON manifest

A companion manifest describes the exact CSV, trial and provenance. Required top-level fields:

- dataset_id
- vessel_id
- loading_condition
- test_condition
- raw_source_reference
- source_type: model_test or sea_trial
- maneuver: straight, turning_circle or zigzag
- scale_basis: full_scale or model_scale
- scale_to_full: 1.0 for full scale, documented model length / full-scale length otherwise
- coordinate_convention: enu
- normalized_csv_sha256: SHA-256 of the exact normalized CSV bytes
- channels: a provenance object for every canonical CSV column

Each channel entry requires:
- unit: exact canonical unit above
- method: measured, derived or estimated
- source_locator: exact sensor/channel, page, table, figure or dataset field
- uncertainty: non-negative numeric value or explicit text such as not_reported
- processing: required for derived or estimated channels

The source locator is a declaration and must be checked against the original evidence during research review. The hash detects accidental file changes; it does not establish the authenticity of the original trial.

## 4. Example manifest skeleton

Replace all placeholders. This file is not a real vessel dataset and will not pass validation until the CSV hash and all source metadata are populated.

{
  "dataset_id": "REPLACE_WITH_UNIQUE_ID",
  "vessel_id": "REPLACE_WITH_EXACT_VESSEL_ID",
  "loading_condition": "REPLACE_WITH_DOCUMENTED_CONDITION",
  "test_condition": "REPLACE_WITH_SPEED_RPM_DEPTH_WEATHER_AND_RUDDER_SCHEDULE",
  "raw_source_reference": "REPLACE_WITH_ORIGINAL_TRIAL_FILE_OR_DOCUMENT",
  "source_type": "sea_trial",
  "maneuver": "turning_circle",
  "scale_basis": "full_scale",
  "scale_to_full": 1.0,
  "coordinate_convention": "enu",
  "normalized_csv_sha256": "REPLACE_WITH_64_CHARACTER_SHA256",
  "channels": {
    "time_s": {"unit": "s", "method": "measured", "source_locator": "sensor/channel", "uncertainty": "not_reported"},
    "x_east_m": {"unit": "m", "method": "derived", "source_locator": "GNSS position", "uncertainty": "not_reported", "processing": "projected to local ENU"},
    "y_north_m": {"unit": "m", "method": "derived", "source_locator": "GNSS position", "uncertainty": "not_reported", "processing": "projected to local ENU"},
    "heading_enu_rad": {"unit": "rad", "method": "derived", "source_locator": "gyrocompass heading", "uncertainty": "not_reported", "processing": "converted to ENU and unwrapped"},
    "surge_mps": {"unit": "m/s", "method": "measured", "source_locator": "speed log / inertial navigation", "uncertainty": "not_reported"},
    "sway_mps": {"unit": "m/s", "method": "estimated", "source_locator": "GNSS and heading", "uncertainty": "not_reported", "processing": "REPLACE_WITH_DOCUMENTED_ESTIMATOR"},
    "yaw_rate_radps": {"unit": "rad/s", "method": "measured", "source_locator": "rate gyro", "uncertainty": "not_reported"},
    "rudder_angle_rad": {"unit": "rad", "method": "measured", "source_locator": "rudder feedback sensor", "uncertainty": "not_reported"},
    "propeller_rps": {"unit": "rev/s", "method": "measured", "source_locator": "shaft tachometer", "uncertainty": "not_reported"}
  }
}

## 5. Quality checks

Run:

python scripts/validate_mmg_trial_data.py --csv PATH --manifest PATH --json-out REPORT.json

The validator checks:
- all canonical columns exist and are unique;
- at least three complete rows are present;
- every channel value is finite numeric data;
- time is strictly increasing;
- manifest metadata and scale are declared;
- channel units and provenance fields are present;
- normalized CSV SHA-256 matches the manifest;
- turning-circle input contains a non-zero rudder command/measurement;
- zig-zag input contains at least two non-zero rudder sign reversals.

The rudder-excitation checks are input-coverage screens only. They do not certify that the vessel completed a valid standard maneuver or reached required overshoot/turning indices.

## 6. Identification readiness and limitations

A dataset passing this validator may be used as an input candidate for later identification design. Before fitting:
- align time bases and quantify sensor latency;
- separate calibration and validation maneuvers;
- inspect actuator feedback and saturation;
- quantify missing data, noise, filtering and derivative-estimation effects;
- check that the maneuver excites the coefficients being estimated;
- perform parameter sensitivity, identifiability and uncertainty analysis.

Do not fit all MMG derivatives simultaneously by default. The available maneuvers may not identify every coefficient independently. The fitting plan must state the parameter subset, fixed priors, bounds, objective function, weighting, solver, initial guesses and validation dataset.
