use std::collections::{HashMap, HashSet};
use std::str::FromStr;
use std::sync::Mutex;

use mt_bagread::qos::{
    RmwQosDurabilityPolicy, RmwQosHistoryPolicy, RmwQosLivelinessPolicy, RmwQosReliabilityPolicy,
};
use r2r::{
    WrappedTypesupport,
    builtin_interfaces::msg::Time,
    geometry_msgs::msg::{
        Point, Pose, PoseWithCovariance, Quaternion, Transform, TransformStamped, Twist,
        TwistWithCovariance, Vector3,
    },
    qos::{DurabilityPolicy, HistoryPolicy, LivelinessPolicy, ReliabilityPolicy},
    sensor_msgs::msg::PointField,
    std_msgs::msg::Header,
};

use anyhow::{Context, anyhow};
use log::{debug, error, info, warn};
use mt_sea::{Ship, ShipKind};
use tokio::sync::mpsc::UnboundedReceiver;

use r2r::nav_msgs::msg::Odometry;
use r2r::rosgraph_msgs::msg::Clock;
use r2r::sensor_msgs::msg::{Imu, PointCloud2};
use r2r::tf2_msgs::msg::TFMessage;

pub async fn wind(name: &str) -> anyhow::Result<UnboundedReceiver<Vec<mt_sea::WindData>>> {
    let kind = ShipKind::Wind(name.to_string());
    let ship = std::sync::Arc::new(
        mt_sea::ship::NetworkShipImpl::init(
            kind.clone(),
            false,
            mt_sea::Qos::Reliable,
            mt_sea::NodeOptions::default(),
        )
        .await?,
    );
    ship.spawn_heartbeat();
    info!("Wind initialized with ship {:?}", kind);

    let (tx, rx) = tokio::sync::mpsc::unbounded_channel();

    tokio::spawn(async move {
        loop {
            match ship.wait_for_wind().await {
                Ok(wind_data) => {
                    tx.send(wind_data).unwrap();
                }
                Err(e) => {
                    error!("{}", e);
                    continue;
                }
            }
        }
    });

    Ok(rx)
}

#[derive(Copy, Clone, Debug, Default)]
pub enum Qos {
    Sensor,
    #[default]
    SystemDefault,
}

impl TryFrom<String> for Qos {
    type Error = anyhow::Error;

    fn try_from(value: String) -> Result<Self, Self::Error> {
        match value.as_str() {
            "sensor" => Ok(Qos::Sensor),
            "system_default" => Ok(Qos::SystemDefault),
            _ => Err(anyhow!("Invalid QoS value")),
        }
    }
}

impl From<Qos> for r2r::QosProfile {
    fn from(value: Qos) -> Self {
        match value {
            Qos::Sensor => r2r::QosProfile::sensor_data(),
            Qos::SystemDefault => r2r::QosProfile::system_default(),
        }
    }
}

#[derive(Clone, Debug)]
pub struct QosR2RMap(r2r::QosProfile);

impl TryFrom<mt_net::Qos> for QosR2RMap {
    type Error = anyhow::Error;
    fn try_from(value: mt_net::Qos) -> Result<Self, Self::Error> {
        Ok(match value {
            mt_net::Qos::Sensor => Self(r2r::QosProfile::sensor_data()),
            mt_net::Qos::SystemDefault => Self(r2r::QosProfile::system_default()),
            mt_net::Qos::Custom(q) => {
                let deadline = std::time::Duration::from_secs(q.deadline.sec)
                    + std::time::Duration::from_nanos(q.deadline.nsec);
                let lifespan = std::time::Duration::from_secs(q.lifespan.sec)
                    + std::time::Duration::from_nanos(q.lifespan.nsec);

                let reliability = match RmwQosReliabilityPolicy::from_str(&q.reliability)? {
                    RmwQosReliabilityPolicy::SystemDefault => ReliabilityPolicy::SystemDefault,
                    RmwQosReliabilityPolicy::Reliable => ReliabilityPolicy::Reliable,
                    RmwQosReliabilityPolicy::BestEffort => ReliabilityPolicy::BestEffort,
                    RmwQosReliabilityPolicy::Unknown => ReliabilityPolicy::Unknown,
                    #[cfg(not(feature = "humble"))]
                    RmwQosReliabilityPolicy::BestAvailable => ReliabilityPolicy::BestAvailable,
                };

                let durability = match RmwQosDurabilityPolicy::from_str(&q.durability)? {
                    RmwQosDurabilityPolicy::SystemDefault => DurabilityPolicy::SystemDefault,
                    RmwQosDurabilityPolicy::TransientLocal => DurabilityPolicy::TransientLocal,
                    RmwQosDurabilityPolicy::Volatile => DurabilityPolicy::Volatile,
                    RmwQosDurabilityPolicy::Unknown => DurabilityPolicy::Unknown,
                    #[cfg(not(feature = "humble"))]
                    RmwQosDurabilityPolicy::BestAvailable => DurabilityPolicy::BestAvailable,
                };

                let history = match RmwQosHistoryPolicy::from_str(&q.history)? {
                    RmwQosHistoryPolicy::SystemDefault => HistoryPolicy::SystemDefault,
                    RmwQosHistoryPolicy::KeepLast => HistoryPolicy::KeepLast,
                    RmwQosHistoryPolicy::KeepAll => HistoryPolicy::KeepAll,
                    RmwQosHistoryPolicy::Unknown => HistoryPolicy::Unknown,
                };

                let depth = q.depth.max(0) as usize;

                let liveliness_dur =
                    std::time::Duration::from_secs(q.liveliness_lease_duration.sec)
                        + std::time::Duration::from_nanos(q.liveliness_lease_duration.nsec);
                let liveliness = match RmwQosLivelinessPolicy::from_str(&q.liveliness)? {
                    RmwQosLivelinessPolicy::SystemDefault => LivelinessPolicy::SystemDefault,
                    RmwQosLivelinessPolicy::Automatic => LivelinessPolicy::Automatic,
                    // Manual-by-node was deprecated by ROS 2 and is absent in Lyrical.
                    RmwQosLivelinessPolicy::ManualByNode => LivelinessPolicy::ManualByTopic,
                    RmwQosLivelinessPolicy::ManualByTopic => LivelinessPolicy::ManualByTopic,
                    RmwQosLivelinessPolicy::Unknown => LivelinessPolicy::Unknown,
                    #[cfg(not(feature = "humble"))]
                    RmwQosLivelinessPolicy::BestAvailable => LivelinessPolicy::BestAvailable,
                };

                // let lease_dur = q.liveliness_lease_duration
                Self(r2r::QosProfile {
                    history,
                    depth,
                    reliability,
                    durability,
                    deadline,
                    lifespan,
                    liveliness,
                    liveliness_lease_duration: liveliness_dur,
                    avoid_ros_namespace_conventions: false,
                })
            }
        })
    }
}
pub async fn run_dyn_wind(
    wind_name: &str,
    ready: tokio::sync::oneshot::Sender<()>,
) -> anyhow::Result<()> {
    let node_name = wind_name.to_owned() + "_node";
    let ctx = r2r::Context::create()?;
    let node = r2r::Node::create(ctx, &node_name, "")?;
    let node = std::sync::Arc::new(Mutex::new(node));

    let mut publishers: HashMap<String, r2r::PublisherUntyped> = HashMap::new();
    let mut unsupported_publishers: HashSet<(String, String)> = HashSet::new();
    let mut missing_qos_warned: HashSet<(String, String)> = HashSet::new();

    let mut wind_receiver = wind(wind_name).await?;

    if ready.send(()).is_err() {
        log::warn!("ros2_r2r wind could not signal to be ready to handle requests");
    }

    while let Some(wind_data) = wind_receiver.recv().await {
        for data in wind_data {
            let publisher_key = (data.topic.clone(), data.msg_type.clone());
            let qos = match data.qos {
                Some(qos) => QosR2RMap::try_from(qos)?.0,
                None => {
                    if missing_qos_warned.insert(publisher_key.clone()) {
                        warn!(
                            "Received message without QOS for topic {} with type {}, choosing system default",
                            data.topic, data.msg_type
                        );
                    }
                    Qos::default().into()
                }
            };
            if unsupported_publishers.contains(&publisher_key) {
                continue;
            }
            let mut existing_pubber = publishers.get(&data.topic);
            if existing_pubber.is_none() {
                let mut lock = node.lock().unwrap();
                let pubber = match lock.create_publisher_untyped(&data.topic, &data.msg_type, qos) {
                    Ok(pubber) => pubber,
                    Err(e) => {
                        warn!(
                            "Skipping ROS2-C publication for topic {} with type {}: {}",
                            data.topic, data.msg_type, e
                        );
                        unsupported_publishers.insert(publisher_key);
                        continue;
                    }
                };

                publishers.insert(data.topic.clone(), pubber);
                existing_pubber = Some(
                    publishers
                        .get(&data.topic)
                        .expect("Just inserted the line before"),
                );
            }
            let pubber = existing_pubber.expect("Should be inserted manually if not exists.");
            match data.data {
                mt_net::SensorTypeMapped::Image(msg) => {
                    let native_t = r2r::sensor_msgs::msg::Image {
                        header: Header {
                            stamp: Time {
                                sec: msg.header.stamp.sec,
                                nanosec: msg.header.stamp.nanosec,
                            },
                            frame_id: msg.header.frame_id,
                        },
                        height: msg.height,
                        width: msg.width,
                        encoding: msg.encoding,
                        is_bigendian: msg.is_bigendian,
                        step: msg.step,
                        data: msg.data,
                    };
                    let raw = native_t
                        .to_serialized_bytes()
                        .context("Error encoding camera CDR")?;
                    pubber.publish_raw(&raw)?;
                }
                mt_net::SensorTypeMapped::CompressedImage(msg) => {
                    let native_t = r2r::sensor_msgs::msg::CompressedImage {
                        header: Header {
                            stamp: Time {
                                sec: msg.header.stamp.sec,
                                nanosec: msg.header.stamp.nanosec,
                            },
                            frame_id: msg.header.frame_id,
                        },
                        format: msg.format,
                        data: msg.data,
                    };
                    let raw = native_t
                        .to_serialized_bytes()
                        .context("Error encoding camera CDR")?;
                    pubber.publish_raw(&raw)?;
                }
                mt_net::SensorTypeMapped::CameraInfo(msg) => {
                    let native_t = r2r::sensor_msgs::msg::CameraInfo {
                        header: Header {
                            stamp: Time {
                                sec: msg.header.stamp.sec,
                                nanosec: msg.header.stamp.nanosec,
                            },
                            frame_id: msg.header.frame_id,
                        },
                        height: msg.height,
                        width: msg.width,
                        distortion_model: msg.distortion_model,
                        d: msg.d,
                        k: msg.k.to_vec(),
                        r: msg.r.to_vec(),
                        p: msg.p.to_vec(),
                        binning_x: msg.binning_x,
                        binning_y: msg.binning_y,
                        roi: r2r::sensor_msgs::msg::RegionOfInterest {
                            x_offset: msg.roi.x_offset,
                            y_offset: msg.roi.y_offset,
                            height: msg.roi.height,
                            width: msg.roi.width,
                            do_rectify: msg.roi.do_rectify,
                        },
                    };
                    let raw = native_t
                        .to_serialized_bytes()
                        .context("Error encoding camera CDR")?;
                    pubber.publish_raw(&raw)?;
                }
                mt_net::SensorTypeMapped::LaserScan(msg) => {
                    let native_t = r2r::sensor_msgs::msg::LaserScan {
                        header: Header {
                            stamp: Time {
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
                    };
                    let raw = native_t
                        .to_serialized_bytes()
                        .context("Error encoding laser scan CDR")?;
                    pubber.publish_raw(&raw)?;
                }
                mt_net::SensorTypeMapped::Lidar(l) => {
                    let native_t = PointCloud2 {
                        header: Header {
                            stamp: Time {
                                sec: l.header.stamp.sec,
                                nanosec: l.header.stamp.nanosec,
                            },
                            frame_id: l.header.frame_id,
                        },
                        height: l.height,
                        width: l.width,
                        fields: l
                            .fields
                            .into_iter()
                            .map(|f| PointField {
                                name: f.name,
                                offset: f.offset,
                                datatype: f.datatype,
                                count: f.count,
                            })
                            .collect(),
                        is_bigendian: l.is_bigendian,
                        point_step: l.point_step,
                        row_step: l.row_step,
                        data: l.data,
                        is_dense: l.is_dense,
                    };
                    let raw = native_t
                        .to_serialized_bytes()
                        .context("Error encoding CDR")?;

                    pubber.publish_raw(&raw)?;

                    debug!("published cloud");
                }
                mt_net::SensorTypeMapped::Imu(imu) => {
                    let native_t = Imu {
                        header: Header {
                            stamp: Time {
                                sec: imu.header.stamp.sec,
                                nanosec: imu.header.stamp.nanosec,
                            },
                            frame_id: imu.header.frame_id,
                        },
                        orientation: Quaternion {
                            x: imu.orientation.x,
                            y: imu.orientation.y,
                            z: imu.orientation.z,
                            w: imu.orientation.w,
                        },
                        orientation_covariance: imu.orientation_covariance.to_vec(),
                        angular_velocity: Vector3 {
                            x: imu.angular_velocity.x,
                            y: imu.angular_velocity.y,
                            z: imu.angular_velocity.z,
                        },
                        angular_velocity_covariance: imu.angular_velocity_covariance.to_vec(),
                        linear_acceleration: Vector3 {
                            x: imu.linear_acceleration.x,
                            y: imu.linear_acceleration.y,
                            z: imu.linear_acceleration.z,
                        },
                        linear_acceleration_covariance: imu.linear_acceleration_covariance.to_vec(),
                    };
                    let raw = native_t
                        .to_serialized_bytes()
                        .context("Error encoding CDR: {e}")?;

                    pubber.publish_raw(&raw)?;
                    debug!("published imu");
                }
                mt_net::SensorTypeMapped::Tf(tf_msg) => {
                    let native_t = TFMessage {
                        transforms: tf_msg
                            .transforms
                            .into_iter()
                            .map(|t| TransformStamped {
                                header: Header {
                                    stamp: Time {
                                        sec: t.header.stamp.sec,
                                        nanosec: t.header.stamp.nanosec,
                                    },
                                    frame_id: t.header.frame_id,
                                },
                                child_frame_id: t.child_frame_id,
                                transform: Transform {
                                    translation: Vector3 {
                                        x: t.transform.translation.x,
                                        y: t.transform.translation.y,
                                        z: t.transform.translation.z,
                                    },
                                    rotation: Quaternion {
                                        x: t.transform.rotation.x,
                                        y: t.transform.rotation.y,
                                        z: t.transform.rotation.z,
                                        w: t.transform.rotation.w,
                                    },
                                },
                            })
                            .collect(),
                    };
                    let raw = native_t
                        .to_serialized_bytes()
                        .context("Error encoding CDR")?;

                    pubber.publish_raw(&raw)?;
                    debug!("published tf");
                }
                mt_net::SensorTypeMapped::Any(raw_data) => {
                    pubber.publish_raw(&raw_data)?;
                    debug!("published raw");
                }
                mt_net::SensorTypeMapped::Clock(clock_msg) => {
                    let native_t = Clock {
                        clock: Time {
                            sec: clock_msg.clock.sec,
                            nanosec: clock_msg.clock.nanosec,
                        },
                    };
                    let raw = native_t
                        .to_serialized_bytes()
                        .context("Error encoding CDR")?;

                    pubber.publish_raw(&raw)?;
                    debug!("published clock");
                }
                mt_net::SensorTypeMapped::Odometry(odometry) => {
                    let native_t = Odometry {
                        header: Header {
                            stamp: Time {
                                sec: odometry.header.stamp.sec,
                                nanosec: odometry.header.stamp.nanosec,
                            },
                            frame_id: odometry.header.frame_id,
                        },
                        child_frame_id: odometry.child_frame_id,
                        pose: PoseWithCovariance {
                            pose: Pose {
                                position: Point {
                                    x: odometry.pose.pose.position.x,
                                    y: odometry.pose.pose.position.y,
                                    z: odometry.pose.pose.position.z,
                                },
                                orientation: Quaternion {
                                    x: odometry.pose.pose.orientation.x,
                                    y: odometry.pose.pose.orientation.y,
                                    z: odometry.pose.pose.orientation.z,
                                    w: odometry.pose.pose.orientation.w,
                                },
                            },
                            covariance: odometry.pose.covariance.to_vec(),
                        },
                        twist: TwistWithCovariance {
                            twist: Twist {
                                linear: Vector3 {
                                    x: odometry.twist.twist.linear.x,
                                    y: odometry.twist.twist.linear.y,
                                    z: odometry.twist.twist.linear.z,
                                },
                                angular: Vector3 {
                                    x: odometry.twist.twist.angular.x,
                                    y: odometry.twist.twist.angular.y,
                                    z: odometry.twist.twist.angular.z,
                                },
                            },
                            covariance: odometry.twist.covariance.to_vec(),
                        },
                    };
                    let raw = native_t
                        .to_serialized_bytes()
                        .context("Error encoding CDR")?;

                    pubber.publish_raw(&raw)?;

                    debug!("published odom");
                }
            }
        }
    }

    Ok(())
}

pub fn get_env_or_default(key: &str, default: &str) -> anyhow::Result<String> {
    match std::env::var(key) {
        Ok(name) => Ok(name),
        Err(e) => match e {
            std::env::VarError::NotPresent => Ok(default.to_owned()),
            std::env::VarError::NotUnicode(_os_string) => Err(anyhow!(
                "Could not fetch env variable because it is not unicode"
            )),
        },
    }
}

#[tokio::main]
#[allow(dead_code)]
async fn main() -> anyhow::Result<()> {
    mt_log::init_filtered("Wind", "WIND_LOG", "info", mt_log::QUIET_ZENOH);

    let wind_name = get_env_or_default("WIND_NAME", "turbine_ros2_c")?;

    let (tx, rx) = tokio::sync::oneshot::channel();
    tokio::spawn(async move {
        // dump ready answer
        _ = rx.await;
    });
    run_dyn_wind(&wind_name, tx).await?; // will never return

    Ok(())
}
