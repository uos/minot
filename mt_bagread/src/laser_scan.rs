//! Field-preserving laser scan conversions for bag decoding and ROS publishing.
use ros2_interfaces_jazzy_rkyv as archived;
use ros2_interfaces_jazzy_serde as serial;

pub fn laser_scan_to_rkyv(
    msg: serial::sensor_msgs::msg::LaserScan,
) -> archived::sensor_msgs::msg::LaserScan {
    archived::sensor_msgs::msg::LaserScan {
        header: archived::std_msgs::msg::Header {
            stamp: archived::builtin_interfaces::msg::Time {
                sec: msg.header.stamp.sec,
                nanosec: msg.header.stamp.nanosec,
            },
            frame_id: msg.header.frame_id,
        },
        angle_min: msg.angle_min,
        angle_max: msg.angle_max,
        angle_increment: msg.angle_increment,
        time_increment: msg.time_increment,
        scan_time: msg.scan_time,
        range_min: msg.range_min,
        range_max: msg.range_max,
        ranges: msg.ranges,
        intensities: msg.intensities,
    }
}

pub fn laser_scan_to_serde(
    msg: archived::sensor_msgs::msg::LaserScan,
) -> serial::sensor_msgs::msg::LaserScan {
    serial::sensor_msgs::msg::LaserScan {
        header: serial::std_msgs::msg::Header {
            stamp: serial::builtin_interfaces::msg::Time {
                sec: msg.header.stamp.sec,
                nanosec: msg.header.stamp.nanosec,
            },
            frame_id: msg.header.frame_id,
        },
        angle_min: msg.angle_min,
        angle_max: msg.angle_max,
        angle_increment: msg.angle_increment,
        time_increment: msg.time_increment,
        scan_time: msg.scan_time,
        range_min: msg.range_min,
        range_max: msg.range_max,
        ranges: msg.ranges,
        intensities: msg.intensities,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn laser_scan_survives_cdr_and_both_conversions() {
        let scan = serial::sensor_msgs::msg::LaserScan {
            header: serial::std_msgs::msg::Header {
                stamp: serial::builtin_interfaces::msg::Time {
                    sec: 1_689_534_551,
                    nanosec: 862_189_494,
                },
                frame_id: "laser".into(),
            },
            angle_min: -3.1,
            angle_max: 3.1,
            angle_increment: -0.006_135_923,
            time_increment: 9.765_625e-5,
            scan_time: 0.1,
            range_min: 0.5,
            range_max: 200.0,
            ranges: vec![1.5, f32::INFINITY, 12.25],
            intensities: vec![10.0, 0.0, 255.0],
        };
        let bytes = cdr::serialize::<_, _, cdr::CdrLe>(&scan, cdr::Infinite).unwrap();
        let decoded: serial::sensor_msgs::msg::LaserScan = cdr::deserialize(&bytes).unwrap();
        assert_eq!(laser_scan_to_serde(laser_scan_to_rkyv(decoded)), scan);
    }
}
