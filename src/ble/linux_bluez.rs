//! Linux BlueZ D-Bus GATT Server & BLE Advertiser using `bluer`.
//!
//! Exposes the exact Slot17 GATT service (`f9cb0001-aa93-4349-a576-0e70a736266f`) so the
//! unmodified Slot17 iOS/Android phone app connects directly over Bluetooth without any
//! Wi-Fi hotspot or external server, plus `f9cb0005-...` for plain JSON Waze overlay alerts.

use std::collections::BTreeSet;
use std::sync::Arc;
use std::time::Duration;

use bluer::adv::{Advertisement, Type as AdvType};
use bluer::gatt::local::{
    Application, Characteristic, CharacteristicNotify, CharacteristicNotifyMethod,
    CharacteristicRead, CharacteristicWrite, CharacteristicWriteMethod, Service,
};
use bluer::Uuid;
use futures_util::FutureExt;
use tokio::sync::broadcast;
use tracing::{info, warn};

use crate::ble::frames::{
    CONTROL_UUID_STR, FRAMES_UUID_STR, INFO_UUID_STR, SERVICE_UUID_STR, WAZE_JSON_UUID_STR,
};
use crate::ble::{BleHub, PhoneControlEvent};

pub fn run_bluez_peripheral(
    initial_name: String,
    ble_hub: Arc<BleHub>,
    on_control: Arc<dyn Fn(PhoneControlEvent) + Send + Sync>,
    shutdown_rx: tokio::sync::oneshot::Receiver<()>,
) {
    let Ok(rt) = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
    else {
        ble_hub.set_link_state("error", Some("failed to build BLE tokio runtime".into()));
        return;
    };

    rt.block_on(async move {
        if let Err(err_msg) =
            serve_async(initial_name, Arc::clone(&ble_hub), on_control, shutdown_rx).await
        {
            warn!(error = %err_msg, "BlueZ BLE GATT peripheral stopped with error");
            ble_hub.set_link_state("error", Some(err_msg));
        }
    });
}

async fn serve_async(
    initial_name: String,
    ble_hub: Arc<BleHub>,
    on_control: Arc<dyn Fn(PhoneControlEvent) + Send + Sync>,
    mut shutdown_rx: tokio::sync::oneshot::Receiver<()>,
) -> Result<(), String> {
    let session = bluer::Session::new()
        .await
        .map_err(|e| format!("BlueZ D-Bus session failed: {e}"))?;
    let adapter = session
        .default_adapter()
        .await
        .map_err(|e| format!("No Bluetooth adapter found: {e}"))?;

    if let Err(e) = adapter.set_powered(true).await {
        warn!(
            error = %e,
            "Could not power on Bluetooth adapter via D-Bus (check `sudo rfkill unblock bluetooth`)"
        );
    }
    if !adapter.is_powered().await.unwrap_or(false) {
        return Err(
            "Bluetooth adapter is powered off or rfkill-blocked (`sudo rfkill unblock bluetooth`)"
                .into(),
        );
    }
    let _ = adapter.set_alias(initial_name.clone()).await;

    let service_uuid = Uuid::parse_str(SERVICE_UUID_STR).unwrap();
    let frames_uuid = Uuid::parse_str(FRAMES_UUID_STR).unwrap();
    let info_uuid = Uuid::parse_str(INFO_UUID_STR).unwrap();
    let control_uuid = Uuid::parse_str(CONTROL_UUID_STR).unwrap();
    let waze_uuid = Uuid::parse_str(WAZE_JSON_UUID_STR).unwrap();

    // 1. FRAMES characteristic (`f9cb0002-...`, Read + Notify): signed binary Slot17 frames
    let hub_frames_read = Arc::clone(&ble_hub);
    let hub_frames_notify = Arc::clone(&ble_hub);
    let frames_char = Characteristic {
        uuid: frames_uuid,
        read: Some(CharacteristicRead {
            read: true,
            fun: Box::new(move |req| {
                let data = hub_frames_read.latest_status_frame();
                let off = (req.offset as usize).min(data.len());
                let slice = data[off..].to_vec();
                async move { Ok(slice) }.boxed()
            }),
            ..Default::default()
        }),
        notify: Some(CharacteristicNotify {
            notify: true,
            method: CharacteristicNotifyMethod::Fun(Box::new(move |mut notifier| {
                let hub = Arc::clone(&hub_frames_notify);
                async move {
                    let mut rx = hub.subscribe_frames();
                    let count = hub.on_subscriber_change(1);
                    info!(subscribers = count, "Phone subscribed to Slot17 BLE frames");

                    // Immediately push latest status frame on subscribe
                    let init_status = hub.latest_status_frame();
                    let _ = notifier.notify(init_status).await;
                    hub.resend_recent_matches();

                    loop {
                        tokio::select! {
                            _ = notifier.stopped() => break,
                            msg = rx.recv() => {
                                match msg {
                                    Ok(frame) => {
                                        if notifier.notify(frame).await.is_err() {
                                            break;
                                        }
                                    }
                                    Err(broadcast::error::RecvError::Lagged(_)) => continue,
                                    Err(broadcast::error::RecvError::Closed) => break,
                                }
                            }
                        }
                    }

                    let rem = hub.on_subscriber_change(-1);
                    info!(subscribers = rem, "Phone unsubscribed from Slot17 BLE frames");
                }
                .boxed()
            })),
            ..Default::default()
        }),
        ..Default::default()
    };

    // 2. INFO characteristic (`f9cb0003-...`, Read): JSON metadata & capability list
    let hub_info_read = Arc::clone(&ble_hub);
    let info_char = Characteristic {
        uuid: info_uuid,
        read: Some(CharacteristicRead {
            read: true,
            fun: Box::new(move |req| {
                let data = hub_info_read.build_info_json_bytes(Some(req.mtu));
                let off = (req.offset as usize).min(data.len());
                let slice = data[off..].to_vec();
                async move { Ok(slice) }.boxed()
            }),
            ..Default::default()
        }),
        ..Default::default()
    };

    // 3. CONTROL characteristic (`f9cb0004-...`, Write): signed commands & operations from phone
    let hub_ctrl_write = Arc::clone(&ble_hub);
    let cb_ctrl = Arc::clone(&on_control);
    let adapter_for_rename = adapter.clone();
    let control_char = Characteristic {
        uuid: control_uuid,
        write: Some(CharacteristicWrite {
            write: true,
            write_without_response: true,
            method: CharacteristicWriteMethod::Fun(Box::new(move |new_value, _req| {
                let hub = Arc::clone(&hub_ctrl_write);
                let cb = Arc::clone(&cb_ctrl);
                let ad = adapter_for_rename.clone();
                async move {
                    if let Some(ev) = hub.handle_control_write(&new_value) {
                        if let PhoneControlEvent::Rename(ref new_name) = ev {
                            let _ = ad.set_alias(new_name.clone()).await;
                        }
                        cb(ev);
                    }
                    Ok(())
                }
                .boxed()
            })),
            ..Default::default()
        }),
        ..Default::default()
    };

    // 4. WAZE_JSON characteristic (`f9cb0005-...`, Read + Notify): plain JSON for Android Waze overlay
    let hub_waze_read = Arc::clone(&ble_hub);
    let hub_waze_notify = Arc::clone(&ble_hub);
    let waze_char = Characteristic {
        uuid: waze_uuid,
        read: Some(CharacteristicRead {
            read: true,
            fun: Box::new(move |req| {
                let data = hub_waze_read.latest_waze_json();
                let off = (req.offset as usize).min(data.len());
                let slice = data[off..].to_vec();
                async move { Ok(slice) }.boxed()
            }),
            ..Default::default()
        }),
        notify: Some(CharacteristicNotify {
            notify: true,
            method: CharacteristicNotifyMethod::Fun(Box::new(move |mut notifier| {
                let hub = Arc::clone(&hub_waze_notify);
                async move {
                    let mut rx = hub.subscribe_waze_json();
                    let _ = notifier.notify(hub.latest_waze_json()).await;
                    loop {
                        tokio::select! {
                            _ = notifier.stopped() => break,
                            msg = rx.recv() => {
                                match msg {
                                    Ok(json_bytes) => {
                                        if notifier.notify(json_bytes).await.is_err() {
                                            break;
                                        }
                                    }
                                    Err(broadcast::error::RecvError::Lagged(_)) => continue,
                                    Err(broadcast::error::RecvError::Closed) => break,
                                }
                            }
                        }
                    }
                }
                .boxed()
            })),
            ..Default::default()
        }),
        ..Default::default()
    };

    let app = Application {
        services: vec![Service {
            uuid: service_uuid,
            primary: true,
            characteristics: vec![frames_char, info_char, control_char, waze_char],
            ..Default::default()
        }],
        ..Default::default()
    };

    let _app_handle = adapter
        .serve_gatt_application(app)
        .await
        .map_err(|e| format!("RegisterApplication failed: {e}"))?;

    let mut service_uuids = BTreeSet::new();
    service_uuids.insert(service_uuid);

    let adv = Advertisement {
        advertisement_type: AdvType::Peripheral,
        service_uuids,
        local_name: Some(initial_name.clone()),
        discoverable: Some(true),
        min_interval: Some(Duration::from_millis(100)),
        max_interval: Some(Duration::from_millis(153)),
        ..Default::default()
    };

    let _adv_handle = adapter
        .advertise(adv)
        .await
        .map_err(|e| format!("RegisterAdvertisement failed: {e}"))?;

    let addr = adapter
        .address()
        .await
        .map(|a| a.to_string())
        .unwrap_or_else(|_| "unknown".into());
    let snap = ble_hub.status_snapshot();
    ble_hub.set_link_state("advertising", None);

    info!(
        adapter = %adapter.name(),
        address = %addr,
        ble_name = %initial_name,
        key_id = %snap.key_id,
        service_uuid = SERVICE_UUID_STR,
        "Slot17 BLE GATT server advertising — ready for direct phone connection without hotspot"
    );

    let _ = (&mut shutdown_rx).await;
    ble_hub.set_link_state("off", None);
    Ok(())
}
