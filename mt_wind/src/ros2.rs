use std::collections::HashMap;

use ros2_client::ros2;
use ros2_client::{NodeName, NodeOptions};

use anyhow::anyhow;
use log::{debug, error, info, warn};
use mt_sea::{Ship, ShipKind};
use tokio::sync::mpsc::UnboundedReceiver;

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

#[derive(Clone, Debug, Default)]
pub enum Qos {
    Sensor,
    #[default]
    SystemDefault,
    Custom(mt_net::QosProfile),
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

impl From<mt_net::Qos> for Qos {
    fn from(value: mt_net::Qos) -> Self {
        match value {
            mt_net::Qos::Sensor => Qos::Sensor,
            mt_net::Qos::SystemDefault => Qos::SystemDefault,
            mt_net::Qos::Custom(qos_profile) => Qos::Custom(qos_profile),
        }
    }
}

impl From<Qos> for ros2::QosPolicies {
    fn from(value: Qos) -> Self {
        match value {
            Qos::Sensor => ros2::QosPolicyBuilder::new()
                .durability(ros2::policy::Durability::Volatile)
                .deadline(ros2::policy::Deadline(ros2::Duration::INFINITE))
                .ownership(ros2::policy::Ownership::Shared)
                .reliability(ros2::policy::Reliability::BestEffort)
                .history(ros2::policy::History::KeepLast { depth: 5 })
                .lifespan(ros2::policy::Lifespan {
                    duration: ros2::Duration::INFINITE,
                })
                .build(),
            _ => ros2::QosPolicyBuilder::new()
                .durability(ros2::policy::Durability::Volatile)
                .deadline(ros2::policy::Deadline(ros2::Duration::INFINITE))
                .ownership(ros2::policy::Ownership::Shared)
                .reliability(ros2::policy::Reliability::Reliable {
                    max_blocking_time: ros2::Duration::from_millis(100),
                })
                .history(ros2::policy::History::KeepLast { depth: 1 })
                .lifespan(ros2::policy::Lifespan {
                    duration: ros2::Duration::INFINITE,
                })
                .build(),
        }
    }
}

pub fn split_package_type(path: &str) -> (String, String) {
    let components: Vec<&str> = path.split('/').filter(|s| !s.is_empty()).collect();
    let package_name = components.first().unwrap_or(&"").to_string();
    let type_name = components.last().unwrap_or(&"").to_string();

    (package_name, type_name)
}

pub fn split_path(path: &str) -> (String, String) {
    let components: Vec<&str> = path.split('/').collect();
    if components.is_empty() || (components.len() == 1 && components[0].is_empty()) {
        return ("/".to_string(), "".to_string());
    }

    let last_element = components.last().unwrap_or(&"").to_string();
    let dir_components = &components[0..components.len().saturating_sub(1)];
    let directory_path = if path.starts_with('/') {
        dir_components.join("/")
    } else {
        format!("/{}", dir_components.join("/"))
    };

    let final_directory_path = if directory_path.is_empty() {
        "/".to_string()
    } else {
        directory_path
    };

    (final_directory_path, last_element)
}

pub async fn run_dyn_wind(
    wind_name: &str,
    ready: tokio::sync::oneshot::Sender<()>,
) -> anyhow::Result<()> {
    let ctx = ros2_client::Context::new()?;
    let node_name = wind_name.to_owned() + "_node";
    let mut node = ctx.new_node(
        NodeName::new("/", &node_name)?,
        NodeOptions::new().enable_rosout(true),
    )?;

    let mut image_publishers = HashMap::new();
    let mut compressed_image_publishers = HashMap::new();
    let mut camera_info_publishers = HashMap::new();
    let mut laser_scan_publishers = HashMap::new();
    let mut cloud_publishers = HashMap::new();
    let mut imu_publishers = HashMap::new();
    let mut odom_publishers = HashMap::new();
    let mut clock_publishers = HashMap::new();
    let mut tf_publishers = HashMap::new();
    let mut any_type_warned = false;

    let mut wind_receiver = wind(wind_name).await?;

    if ready.send(()).is_err() {
        log::warn!("ros2 wind could not signal to be ready to handle requests");
    }

    while let Some(wind_data) = wind_receiver.recv().await {
        for data in wind_data {
            let qos = match data.qos {
                Some(qos) => ros2::QosPolicies::from(Qos::from(qos)),
                None => {
                    warn!("Received message without QOS, choosing system default");
                    // TODO debounce warning or only use info
                    Qos::default().into()
                }
            };
            let qos = ros2_client::QosProfile::from(&qos);
            let topic_parse = split_path(&data.topic);
            let wanted_topic = ros2_client::Name::new(&topic_parse.0, &topic_parse.1).unwrap();
            let (package_name, type_name) = split_package_type(&data.msg_type);
            let pub_type = ros2_client::MessageTypeName::new(&package_name, &type_name);

            match data.data {
                mt_net::SensorTypeMapped::Image(msg) => {
                    if !image_publishers.contains_key(&topic_parse) {
                        let publisher = node.create_publisher::<ros2_interfaces_jazzy_serde::sensor_msgs::msg::Image>(
                            &node.create_topic(&wanted_topic, pub_type, &qos)?, None)?;
                        image_publishers.insert(topic_parse.clone(), publisher);
                    }
                    image_publishers
                        .get(&topic_parse)
                        .expect("Publisher exists")
                        .async_publish(mt_bagread::camera::image_to_serde(msg))
                        .await?;
                }
                mt_net::SensorTypeMapped::CompressedImage(msg) => {
                    if !compressed_image_publishers.contains_key(&topic_parse) {
                        let publisher = node.create_publisher::<ros2_interfaces_jazzy_serde::sensor_msgs::msg::CompressedImage>(
                            &node.create_topic(&wanted_topic, pub_type, &qos)?, None)?;
                        compressed_image_publishers.insert(topic_parse.clone(), publisher);
                    }
                    compressed_image_publishers
                        .get(&topic_parse)
                        .expect("Publisher exists")
                        .async_publish(mt_bagread::camera::compressed_image_to_serde(msg))
                        .await?;
                }
                mt_net::SensorTypeMapped::CameraInfo(msg) => {
                    if !camera_info_publishers.contains_key(&topic_parse) {
                        let publisher = node.create_publisher::<ros2_interfaces_jazzy_serde::sensor_msgs::msg::CameraInfo>(
                            &node.create_topic(&wanted_topic, pub_type, &qos)?, None)?;
                        camera_info_publishers.insert(topic_parse.clone(), publisher);
                    }
                    camera_info_publishers
                        .get(&topic_parse)
                        .expect("Publisher exists")
                        .async_publish(mt_bagread::camera::camera_info_to_serde(msg))
                        .await?;
                }
                mt_net::SensorTypeMapped::LaserScan(msg) => {
                    if !laser_scan_publishers.contains_key(&topic_parse) {
                        let publisher = node.create_publisher::<ros2_interfaces_jazzy_serde::sensor_msgs::msg::LaserScan>(
                            &node.create_topic(&wanted_topic, pub_type, &qos)?, None)?;
                        laser_scan_publishers.insert(topic_parse.clone(), publisher);
                    }
                    laser_scan_publishers
                        .get(&topic_parse)
                        .expect("Publisher exists")
                        .async_publish(mt_bagread::laser_scan::laser_scan_to_serde(msg))
                        .await?;
                }
                mt_net::SensorTypeMapped::Lidar(cloud_msg) => {
                    let mut existing_pubber = cloud_publishers.get(&topic_parse);
                    if existing_pubber.is_none() {
                        let pubber = node
                            .create_publisher::<ros2_interfaces_jazzy_serde::sensor_msgs::msg::PointCloud2>(
                                &node.create_topic(&wanted_topic, pub_type, &qos).unwrap(),
                                None,
                            )
                            .unwrap();
                        cloud_publishers.insert(topic_parse.clone(), pubber);
                        existing_pubber = Some(
                            cloud_publishers
                                .get(&topic_parse)
                                .expect("Just inserted the line before"),
                        );
                    }
                    let pubber =
                        existing_pubber.expect("Should be inserted manually if not exists.");
                    // reinterpret-cast from rkyv serializable type to serde serial type
                    let cloud_msg = unsafe {
                        std::mem::transmute::<
                            ros2_interfaces_jazzy_rkyv::sensor_msgs::msg::PointCloud2,
                            ros2_interfaces_jazzy_serde::sensor_msgs::msg::PointCloud2,
                        >(cloud_msg)
                    };
                    pubber.async_publish(cloud_msg).await?;

                    debug!("published cloud");
                }
                mt_net::SensorTypeMapped::Imu(imu) => {
                    let mut existing_pubber = imu_publishers.get(&topic_parse);
                    if existing_pubber.is_none() {
                        let pubber = node
                            .create_publisher::<ros2_interfaces_jazzy_serde::sensor_msgs::msg::Imu>(
                                &node.create_topic(&wanted_topic, pub_type, &qos).unwrap(),
                                None,
                            )
                            .unwrap();
                        imu_publishers.insert(topic_parse.clone(), pubber);
                        existing_pubber = Some(
                            imu_publishers
                                .get(&topic_parse)
                                .expect("Just inserted the line before"),
                        );
                    }
                    let pubber =
                        existing_pubber.expect("Should be inserted manually if not exists.");
                    let imu = unsafe {
                        std::mem::transmute::<
                            ros2_interfaces_jazzy_rkyv::sensor_msgs::msg::Imu,
                            ros2_interfaces_jazzy_serde::sensor_msgs::msg::Imu,
                        >(imu)
                    };

                    pubber.async_publish(imu).await?;
                    debug!("published imu");
                }
                mt_net::SensorTypeMapped::Tf(tf_msg) => {
                    let mut existing_pubber = tf_publishers.get(&topic_parse);
                    if existing_pubber.is_none() {
                        let pubber = node
                            .create_publisher::<ros2_interfaces_jazzy_serde::tf2_msgs::msg::TFMessage>(
                                &node.create_topic(&wanted_topic, pub_type, &qos).unwrap(),
                                None,
                            )
                            .unwrap();
                        tf_publishers.insert(topic_parse.clone(), pubber);
                        existing_pubber = Some(
                            tf_publishers
                                .get(&topic_parse)
                                .expect("Just inserted the line before"),
                        );
                    }
                    let pubber =
                        existing_pubber.expect("Should be inserted manually if not exists.");

                    pubber.async_publish(tf_message_to_serde(tf_msg)).await?;
                    debug!("published tf");
                }
                mt_net::SensorTypeMapped::Any(_) => {
                    if !any_type_warned {
                        warn!(
                            "Any-Types are not supported for RustDDS due to API incompatibilities, skipping."
                        );
                        any_type_warned = true;
                    }
                }
                mt_net::SensorTypeMapped::Odometry(odom_msg) => {
                    let mut existing_pubber = odom_publishers.get(&topic_parse);
                    if existing_pubber.is_none() {
                        let pubber = node
                            .create_publisher::<ros2_interfaces_jazzy_serde::nav_msgs::msg::Odometry>(
                                &node.create_topic(&wanted_topic, pub_type, &qos).unwrap(),
                                None,
                            )
                            .unwrap();
                        odom_publishers.insert(topic_parse.clone(), pubber);
                        existing_pubber = Some(
                            odom_publishers
                                .get(&topic_parse)
                                .expect("Just inserted the line before"),
                        );
                    }
                    let pubber =
                        existing_pubber.expect("Should be inserted manually if not exists.");
                    let odom_msg = unsafe {
                        std::mem::transmute::<
                            ros2_interfaces_jazzy_rkyv::nav_msgs::msg::Odometry,
                            ros2_interfaces_jazzy_serde::nav_msgs::msg::Odometry,
                        >(odom_msg)
                    };

                    pubber.async_publish(odom_msg).await?;
                    debug!("published odometry");
                }
                mt_net::SensorTypeMapped::Clock(clock_msg) => {
                    let mut existing_pubber = clock_publishers.get(&topic_parse);
                    if existing_pubber.is_none() {
                        let pubber = node
                            .create_publisher::<ros2_interfaces_jazzy_serde::rosgraph_msgs::msg::Clock>(
                                &node.create_topic(&wanted_topic, pub_type, &qos).unwrap(),
                                None,
                            )
                            .unwrap();
                        clock_publishers.insert(topic_parse.clone(), pubber);
                        existing_pubber = Some(
                            clock_publishers
                                .get(&topic_parse)
                                .expect("Just inserted the line before"),
                        );
                    }
                    let pubber =
                        existing_pubber.expect("Should be inserted manually if not exists.");
                    let clock_msg = unsafe {
                        std::mem::transmute::<
                            ros2_interfaces_jazzy_rkyv::rosgraph_msgs::msg::Clock,
                            ros2_interfaces_jazzy_serde::rosgraph_msgs::msg::Clock,
                        >(clock_msg)
                    };

                    pubber.async_publish(clock_msg).await?;
                    debug!("published clock");
                }
            }
        }
    }

    Ok(())
}

fn tf_message_to_serde(
    msg: ros2_interfaces_jazzy_rkyv::tf2_msgs::msg::TFMessage,
) -> ros2_interfaces_jazzy_serde::tf2_msgs::msg::TFMessage {
    use ros2_interfaces_jazzy_serde::builtin_interfaces::msg::Time;
    use ros2_interfaces_jazzy_serde::geometry_msgs::msg::{
        Quaternion, Transform, TransformStamped, Vector3,
    };
    use ros2_interfaces_jazzy_serde::std_msgs::msg::Header;

    ros2_interfaces_jazzy_serde::tf2_msgs::msg::TFMessage {
        transforms: msg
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
    }
}

// TODO share in module so both submodules can uzse it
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

    let wind_name = get_env_or_default("wind_name", "turbine_ros2")?;

    let (tx, rx) = tokio::sync::oneshot::channel();
    tokio::spawn(async move {
        // dump ready answer
        _ = rx.await;
    });
    run_dyn_wind(&wind_name, tx).await?; // will never return

    Ok(())
}
