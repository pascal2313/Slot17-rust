use std::path::PathBuf;

use slot17_rust::ble::frames::{
    decode_control_frame, decode_pi_frame_to_json, encode_control_frame,
    encode_op_frames_json_bytes, format_pairing_code, hex_decode, hex_encode,
    key_from_raw_code_bytes, key_id, match_key, parse_pairing_code, unpack_deflate_json,
    BleChannelInput, BleFrameEncoder, BleFrameError, BleMatchInput, BleStatusInput,
    DecodedControlFrame, PieceAssembler, ReplayAcceptor, ACTION_OFF, ACTION_RENAME, KEY_BYTES,
    OP_MAX_BYTES, STATE_MAX_BYTES,
};
use slot17_rust::ble::{BleCredentials, BleHub, PhoneControlEvent};
use slot17_rust::config::BleConfig;

fn load_ble_fixture() -> serde_json::Value {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests")
        .join("fixtures")
        .join("ble-frames.json");
    let raw = std::fs::read_to_string(&path).expect("read tests/fixtures/ble-frames.json");
    serde_json::from_str(&raw).expect("parse ble-frames.json")
}

fn key32(hex_str: &str) -> [u8; KEY_BYTES] {
    let v = hex_decode(hex_str).expect("valid key hex");
    assert_eq!(v.len(), KEY_BYTES);
    let mut out = [0u8; KEY_BYTES];
    out.copy_from_slice(&v);
    out
}

#[test]
fn ble_wire_protocol_matches_slot17_parity_vectors() {
    let spec = load_ble_fixture();
    let key = key32(spec["key"].as_str().unwrap());

    // 1. Key ID & match_key SHA-256 truncation parity
    assert_eq!(key_id(&key), spec["key_id"].as_str().unwrap());
    for mk in spec["match_keys"].as_array().unwrap() {
        let id = mk["id"].as_str().unwrap();
        let expected_hex = mk["key"].as_str().unwrap();
        assert_eq!(hex_encode(&match_key(id)), expected_hex);
    }

    // 2. Exact byte-for-byte encoding AND decoding of status, matches, channels, reply
    let boot: u32 = 1_359_458_311;
    let mut encoder = BleFrameEncoder::new(key, boot);

    let encoded_status = encoder.encode_status(&BleStatusInput {
        state: "running".into(),
        windows: 14_400,
        hits: 37,
        quiet_windows: 0,
        quiet_alarm_windows: 240,
        whole_band_windows: 12,
        heartbeat_unchanged_s: 0.4,
        floor_db: Some(-1.6),
    });

    let encoded_matches = encoder.encode_matches(&[
        BleMatchInput {
            id: "20261122-150122-000000Z_watch_382.5MHz/9f2c".into(),
            ch: 154,
            strength_db: Some(55.2),
            age_s: 0.12,
            rule: Some("standard".into()),
        },
        BleMatchInput {
            id: "20261122-150122-000000Z_watch_382.5MHz/a03e".into(),
            ch: 9,
            strength_db: None,
            age_s: 1.5,
            rule: Some("coherent".into()),
        },
    ]);
    assert_eq!(encoded_matches.len(), 1);

    let encoded_channels = encoder.encode_channels(&[
        BleChannelInput {
            id: "20261122-150122-000000Z_watch_382.5MHz/9f2c".into(),
            ch: 154,
            freq_mhz: 383.8625,
            strength_db: Some(55.2),
            age_s: 0.1,
            hits_60s: 3,
            rising: true,
            call: false,
            approx_time: false,
            standby: false,
            activity: Some("active".into()),
        },
        BleChannelInput {
            id: "20261122-150122-000000Z_watch_382.5MHz/a03e".into(),
            ch: 9,
            freq_mhz: 380.2375,
            strength_db: None,
            age_s: 1.5,
            hits_60s: 1,
            rising: false,
            call: true,
            approx_time: true,
            standby: false,
            activity: None,
        },
    ]);

    let encoded_reply = encoder.encode_reply(ACTION_RENAME, true, "Bluetooth name: Car 2");

    let frames = spec["frames"].as_array().unwrap();
    assert_eq!(hex_encode(&encoded_status), frames[0]["hex"].as_str().unwrap());
    assert_eq!(
        hex_encode(&encoded_matches[0]),
        frames[1]["hex"].as_str().unwrap()
    );
    assert_eq!(
        hex_encode(&encoded_channels),
        frames[2]["hex"].as_str().unwrap()
    );
    assert_eq!(hex_encode(&encoded_reply), frames[3]["hex"].as_str().unwrap());

    for f in frames {
        let raw = hex_decode(f["hex"].as_str().unwrap()).unwrap();
        let decoded = decode_pi_frame_to_json(&raw, &key).expect("decode valid Pi frame");
        assert_eq!(&decoded, &f["decoded"], "mismatch in frame {}", f["name"]);
    }

    let mut standby_encoder = BleFrameEncoder::new(key, boot);
    let standby_frame = standby_encoder.encode_channels(&[BleChannelInput {
        id: "session/pulse-1".into(),
        ch: 44,
        freq_mhz: 381.1125,
        strength_db: Some(18.0),
        age_s: 0.0,
        hits_60s: 1,
        rising: false,
        call: false,
        approx_time: false,
        standby: true,
        activity: None,
    }]);
    let decoded_standby = decode_pi_frame_to_json(&standby_frame, &key).unwrap();
    assert_eq!(decoded_standby["channels"][0]["standby"], true);

    // 3. Tampered HMAC-SHA256 frame MUST be rejected with BadSignature
    let tampered = hex_decode(spec["tampered"].as_str().unwrap()).unwrap();
    assert_eq!(
        decode_pi_frame_to_json(&tampered, &key),
        Err(BleFrameError::BadSignature)
    );

    // 4. Multi-piece raw DEFLATE `state` and `file` messages decode & round-trip
    for msg in spec["messages"].as_array().unwrap() {
        let mut assembler = PieceAssembler::new(2, STATE_MAX_BYTES);
        let mut completed: Option<Vec<u8>> = None;
        for f_hex in msg["frames"].as_array().unwrap() {
            let raw = hex_decode(f_hex.as_str().unwrap()).unwrap();
            let decoded = decode_pi_frame_to_json(&raw, &key).expect("decode piece frame");
            assert_eq!(decoded["kind"], msg["kind"]);
            let m_id = decoded["message"].as_u64().unwrap() as u16;
            let idx = decoded["index"].as_u64().unwrap() as u16;
            let cnt = decoded["count"].as_u64().unwrap() as u16;
            let p_bytes = hex_decode(decoded["data"].as_str().unwrap()).unwrap();
            completed = assembler.add(m_id, idx, cnt, &p_bytes).expect("add piece");
        }
        let packed = completed.expect("all pieces assembled");
        let inflated = unpack_deflate_json(&packed, STATE_MAX_BYTES).expect("inflate raw DEFLATE");
        assert_eq!(&inflated, &msg["json"]);
    }

    // Round-trip our own raw DEFLATE state encoder -> PieceAssembler -> unpack_deflate_json
    let custom_doc = &spec["messages"][0]["json"];
    let state_frames = encoder.encode_state_json(custom_doc).expect("encode state");
    assert!(state_frames.len() >= 2);
    let mut rt_asm = PieceAssembler::new(2, STATE_MAX_BYTES);
    let mut rt_done = None;
    for sf in &state_frames {
        assert!(sf.len() <= 180);
        let dec = decode_pi_frame_to_json(sf, &key).unwrap();
        let data = hex_decode(dec["data"].as_str().unwrap()).unwrap();
        rt_done = rt_asm
            .add(
                dec["message"].as_u64().unwrap() as u16,
                dec["index"].as_u64().unwrap() as u16,
                dec["count"].as_u64().unwrap() as u16,
                &data,
            )
            .unwrap();
    }
    let rt_json = unpack_deflate_json(&rt_done.unwrap(), STATE_MAX_BYTES).unwrap();
    assert_eq!(&rt_json, custom_doc);

    // 5. Phone -> Pi multi-piece operations (`ACTION_OP`) & control frames (`rename`, `off`)
    for op_case in spec["operations"].as_array().unwrap() {
        let text = op_case["text"].as_str().unwrap();
        let op_boot = op_case["boot"].as_u64().unwrap() as u32;
        let op_counter = op_case["counter"].as_u64().unwrap() as u32;
        let op_msg = op_case["message"].as_u64().unwrap() as u16;
        let expected_frames = op_case["frames"].as_array().unwrap();

        let built =
            encode_op_frames_json_bytes(&key, op_boot, op_counter, op_msg, text.as_bytes())
                .unwrap();
        assert_eq!(built.len(), expected_frames.len());

        let mut asm = PieceAssembler::new(4, OP_MAX_BYTES);
        let mut assembled = None;
        for (i, ef) in expected_frames.iter().enumerate() {
            let ef_hex = ef.as_str().unwrap();
            assert_eq!(hex_encode(&built[i]), ef_hex);
            let raw = hex_decode(ef_hex).unwrap();
            match decode_control_frame(&raw, &key).expect("decode op control frame") {
                DecodedControlFrame::OpPiece {
                    boot: b,
                    counter: c,
                    message,
                    index,
                    count,
                    data,
                } => {
                    assert_eq!(b, op_boot);
                    assert_eq!(c, op_counter);
                    assert_eq!(message, op_msg);
                    assembled = asm.add(message, index, count, &data).unwrap();
                }
                other => panic!("expected OpPiece, got {other:?}"),
            }
        }
        let op_json: serde_json::Value =
            serde_json::from_slice(&assembled.expect("op assembled")).unwrap();
        assert_eq!(&op_json, &op_case["op"]);
    }

    for ctrl in spec["controls"].as_array().unwrap() {
        let act_str = ctrl["action"].as_str().unwrap();
        let name = ctrl["name"].as_str().unwrap();
        let c_boot = ctrl["boot"].as_u64().unwrap() as u32;
        let c_cnt = ctrl["counter"].as_u64().unwrap() as u32;
        let c_hex = ctrl["hex"].as_str().unwrap();
        let act_code = if act_str == "rename" {
            ACTION_RENAME
        } else {
            ACTION_OFF
        };

        let built = encode_control_frame(&key, c_boot, c_cnt, act_code, name).unwrap();
        assert_eq!(hex_encode(&built), c_hex);

        let decoded = decode_control_frame(&built, &key).unwrap();
        match (act_str, decoded) {
            ("rename", DecodedControlFrame::Rename { boot: b, counter: c, name: n }) => {
                assert_eq!((b, c, n.as_str()), (c_boot, c_cnt, name));
            }
            ("off", DecodedControlFrame::Off { boot: b, counter: c }) => {
                assert_eq!((b, c), (c_boot, c_cnt));
            }
            other => panic!("unexpected decoded control: {other:?}"),
        }
    }

    // 6. ReplayAcceptor sequence parity
    let mut acceptor = ReplayAcceptor::new(8);
    for step in spec["sequence"].as_array().unwrap() {
        let s_boot = step["boot"].as_u64().unwrap() as u32;
        let s_cnt = step["counter"].as_u64().unwrap() as u32;
        let expected = step["accept"].as_bool().unwrap();
        assert_eq!(acceptor.accept(s_boot, s_cnt), expected);
    }
}

#[test]
fn ble_pairing_codes_match_all_slot17_vectors_and_refusals() {
    let spec = load_ble_fixture();

    for pc in spec["pairing_codes"].as_array().unwrap() {
        let bytes_vec = hex_decode(pc["bytes"].as_str().unwrap()).unwrap();
        let mut raw16 = [0u8; 16];
        raw16.copy_from_slice(&bytes_vec);

        let formatted = format_pairing_code(&raw16);
        assert_eq!(formatted, pc["code"].as_str().unwrap());

        let parsed = parse_pairing_code(&formatted).expect("parse canonical code");
        assert_eq!(parsed, raw16);

        let derived_key = key_from_raw_code_bytes(&parsed);
        assert_eq!(hex_encode(&derived_key), pc["key"].as_str().unwrap());
        assert_eq!(key_id(&derived_key), pc["key_id"].as_str().unwrap());
    }

    for tc in spec["pairing_codes_typed"].as_array().unwrap() {
        let typed = tc["typed"].as_str().unwrap();
        let expected = hex_decode(tc["bytes"].as_str().unwrap()).unwrap();
        let parsed = parse_pairing_code(typed).unwrap_or_else(|e| {
            panic!("failed to parse valid typed code {typed:?}: {e}");
        });
        assert_eq!(parsed.as_slice(), expected.as_slice());
    }

    for bad in spec["pairing_codes_refused"].as_array().unwrap() {
        let s = bad.as_str().unwrap();
        assert!(
            parse_pairing_code(s).is_err(),
            "expected invalid pairing code {s:?} to be refused"
        );
    }
}

#[test]
fn ble_hub_end_to_end_control_and_replay_window() {
    let cfg = BleConfig {
        enabled: true,
        name: "Slot17".into(),
        pairing_code: "000G-40R4-0M30-E209-185G-R38E-1W1".into(),
        pairing_code_file: PathBuf::new(),
    };
    let creds = BleCredentials::load_or_create(&cfg).expect("load explicit pairing code");
    assert_eq!(creds.key_id, "1fa48667");

    let boot = 0x5107_1700;
    let hub = BleHub::new(&cfg, &creds, boot);
    hub.on_subscriber_change(1);
    let mut rx = hub.subscribe_frames();

    // Latest status frame carries counter = 1; phone echoes (boot, counter=1) to rename
    let rename_cmd =
        encode_control_frame(&creds.key, boot, 1, ACTION_RENAME, "Golf-GTI").unwrap();
    let ev = hub.handle_control_write(&rename_cmd);
    assert!(matches!(ev, Some(PhoneControlEvent::Rename(ref n)) if n == "Golf-GTI"));

    let reply_bytes = rx.try_recv().expect("signed REPLY frame emitted");
    let reply_json = decode_pi_frame_to_json(&reply_bytes, &creds.key).unwrap();
    assert_eq!(reply_json["kind"], "reply");
    assert_eq!(reply_json["ok"], true);
    assert_eq!(reply_json["text"], "Bluetooth name: Golf-GTI");

    // Replaying exact same counter for rename MUST be refused
    let replay_ev = hub.handle_control_write(&rename_cmd);
    assert!(replay_ev.is_none());
    let replay_reply = decode_pi_frame_to_json(&rx.try_recv().unwrap(), &creds.key).unwrap();
    assert_eq!(replay_reply["ok"], false);
}
