// Copyright (c) 2023 Linaro LTD
// SPDX-License-Identifier: Apache-2.0

// This crate needs access to kconfig variables.  This is an example of how to do that.  The
// zephyr-build must be a build dependency.

use std::fs::File;
use std::io::Write;
use std::path::PathBuf;
use zephyr_build::devicetree::{DeviceTree, augment::load_augments};

fn main() {
    let out_dir = PathBuf::from(std::env::var("OUT_DIR").unwrap());

    // Load devicetree
    let dts_path = out_dir.join("../../zephyr.dts");
    let dt_gen = out_dir.join("../../devicetree_generated.h");
    let dt = DeviceTree::new(&dts_path, &dt_gen);

    // Find all tmp11x nodes
    let mut instances = Vec::new();
    // ... (walk tree to find matching nodes)

    // Generate Rust instance statics
    let mut rust_instances = File::create(out_dir.join("instances.rs")).unwrap();
    for (idx, node) in instances.iter().enumerate() {
        writeln!(rust_instances,
            "#[no_mangle]\npub static mut TMP11XDRIVER_DATA_{}: Tmp11xDriverData = \
             unsafe {{ core::mem::zeroed() }};",
            idx
        ).unwrap();
        writeln!(rust_instances,
            "#[no_mangle]\npub static TMP11XDRIVER_CONFIG_{}: Tmp11xDriverConfig = \
             unsafe {{ core::mem::zeroed() }};",
            idx
        ).unwrap();
    }

    // Generate C registration code
    let mut c_file = File::create(out_dir.join("../../tmp11x_rs_dt.c")).unwrap();
    writeln!(c_file, "#define DT_DRV_COMPAT ti_tmp11x_rs").unwrap();
    writeln!(c_file, "#include <zephyr/device.h>").unwrap();
    writeln!(c_file, "#include <zephyr/drivers/sensor.h>").unwrap();
    writeln!(c_file, "extern struct sensor_driver_api TMP11XDRIVER_DRIVER_API;").unwrap();
    writeln!(c_file, "extern int __tmp11xdriver_init(const struct device *);").unwrap();

    writeln!(c_file, "\n#define DEFINE_TMP11X_RS(_num) \\").unwrap();
    writeln!(c_file, "    extern struct tmp11x_rs_data TMP11XDRIVER_DATA_##_num; \\").unwrap();
    writeln!(c_file, "    extern struct tmp11x_rs_config TMP11XDRIVER_CONFIG_##_num; \\").unwrap();
    writeln!(c_file, "    SENSOR_DEVICE_DT_INST_DEFINE(_num, \\").unwrap();
    writeln!(c_file, "        __tmp11xdriver_init, \\").unwrap();
    writeln!(c_file, "        PM_DEVICE_DT_INST_GET(_num), \\").unwrap();
    writeln!(c_file, "        &TMP11XDRIVER_DATA_##_num, \\").unwrap();
    writeln!(c_file, "        &TMP11XDRIVER_CONFIG_##_num, \\").unwrap();
    writeln!(c_file, "        POST_KERNEL, CONFIG_SENSOR_INIT_PRIORITY, \\").unwrap();
    writeln!(c_file, "        &TMP11XDRIVER_DRIVER_API)").unwrap();

    writeln!(c_file, "\nDT_INST_FOREACH_STATUS_OKAY(DEFINE_TMP11X_RS)").unwrap();

    println!("cargo:rerun-if-changed=build.rs");
}