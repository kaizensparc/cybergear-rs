//! Tests replaying the OTA exchange against a simulated motor whose
//! bootloader follows the disassembled state machine (see the module docs).

use super::*;
use crate::transport::mock::MockTransport;
use std::sync::{Arc, Mutex};
use std::time::Instant;

const MOTOR: u8 = 64;
const HOST: u8 = 1;
const UID: [u8; 8] = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88];

/// A synthetic app image: valid vector table, version block "9.8.7.6".
fn synthetic_image(len: usize) -> Vec<u8> {
    let mut b: Vec<u8> = (0..len).map(|i| (i * 7 + 3) as u8).collect();
    b[0..4].copy_from_slice(&0x2000_7028u32.to_le_bytes());
    b[4..8].copy_from_slice(&0x0800_2211u32.to_le_bytes());
    let vb = VERSION_BLOCK_OFFSET;
    b[vb..vb + 0x40].fill(0);
    b[vb..vb + 7].copy_from_slice(b"9.8.7.6");
    b[vb + 0x10..vb + 0x15].copy_from_slice(&[b'V', 9, 8, 7, 6]);
    b[vb + 0x20..vb + 0x2B].copy_from_slice(b"Dec 15 2026");
    b[vb + 0x30..vb + 0x38].copy_from_slice(b"12:34:56");
    b
}

fn image(len: usize) -> FirmwareImage {
    FirmwareImage::parse(synthetic_image(len)).expect("valid synthetic image")
}

#[derive(Debug, Default)]
struct Sim {
    in_bootloader: bool,
    flash: Vec<u8>,
    packcnt: u32,
    info: Option<(u32, u32)>,
    done: bool,
    /// Drop the reply to these data packets once.
    drop_reply_once: Vec<u32>,
    /// Pretend these packets got lost on the bus (no write, no reply), once.
    lose_frame_once: Vec<u32>,
    /// Ignore `start` (app refuses, e.g. wrong UID handling).
    ignore_start: bool,
    starts_seen: u32,
    mode: u8,
    /// Hold the ack of these data packets until the next frame arrives (an
    /// ack later than the host's ack timeout), once.
    delay_reply_once: Vec<u32>,
    /// Replies held back, delivered before the reply to the next frame.
    held: Vec<RawFrame>,
    /// Backup + erase time after `start`: frames received meanwhile are
    /// queued and handled (after the `start` ack) once it is over.
    erase_for: Option<Duration>,
    erasing_until: Option<Instant>,
    backlog: Vec<RawFrame>,
    /// `start` frames the bootloader saw in its loop (after the erase).
    starts_in_loop: u32,
    /// The bootloader acknowledges every `start` seen in its loop (the real
    /// one ignores them): stray type-11 acks must not confuse the host.
    ack_every_start: bool,
    /// Report the versions of the user's motor (app 0.3.3.2, bootloader
    /// built Oct 11 2022) instead of the factory image's.
    old_motor: bool,
}

/// Bootloader block of Xiaomi's factory image (0x0800_0800).
const FACTORY_BOOT_TAG: [u8; 16] = [b'V', 0, 1, 5, 1, 0x07, 0xE7, 7, 6, 15, 34, 21, 0, 0, 0, 0];
/// Assumed bootloader block of the user's motor (built Oct 11 2022 17:49:55).
const OLD_BOOT_TAG: [u8; 16] = [b'V', 0, 1, 5, 1, 0x07, 0xE6, 10, 11, 17, 49, 55, 0, 0, 0, 0];

fn pad16(s: &[u8]) -> [u8; 16] {
    let mut b = [0u8; 16];
    b[..s.len()].copy_from_slice(s);
    b
}

/// The type-9 answer of the simulated app: version strings, the
/// configuration table (CAN_ID = 64), nothing else.
fn param_frames(old: bool, index: u16, host: u8) -> Vec<RawFrame> {
    let i = index.to_le_bytes();
    let id = ext_id(TYPE_PARA_READ, u16::from(MOTOR), host);
    let s16 = match (index, old) {
        (index::APP_CODE_VERSION, false) => Some(pad16(b"1.2.0.0")),
        (index::APP_CODE_VERSION, true) => Some(pad16(b"0.3.3.2")),
        (index::APP_BUILD_DATE, false) => Some(pad16(b"Jul  6 2023")),
        (index::APP_BUILD_DATE, true) => Some(pad16(b"Nov  2 2022")),
        (index::APP_BUILD_TIME, false) => Some(pad16(b"17:39:14")),
        (index::APP_BUILD_TIME, true) => Some(pad16(b"17:49:31")),
        (index::BOOT_CODE_VERSION, false) => Some(FACTORY_BOOT_TAG),
        (index::BOOT_CODE_VERSION, true) => Some(OLD_BOOT_TAG),
        (index::BOOT_BUILD_DATE, false) => Some(pad16(b"Jul  6 2023")),
        (index::BOOT_BUILD_DATE, true) => Some(pad16(b"Oct 11 2022")),
        (index::BOOT_BUILD_TIME, false) => Some(pad16(b"15:34:21")),
        (index::BOOT_BUILD_TIME, true) => Some(pad16(b"17:49:55")),
        _ => None,
    };
    if let Some(s16) = s16 {
        return (0..4)
            .map(|k| {
                let c = &s16[k * 4..k * 4 + 4];
                (
                    id,
                    [
                        i[0],
                        i[1],
                        PARAM_KIND_STRING,
                        k as u8,
                        c[0],
                        c[1],
                        c[2],
                        c[3],
                    ],
                )
            })
            .collect();
    }
    let k = usize::from(index.wrapping_sub(CONFIG_TABLE_BASE));
    match CONFIG_TABLE_V12.get(k) {
        Some(&(name, kind)) => {
            let v: [u8; 4] = match (name, kind) {
                ("CAN_ID", _) => [MOTOR, 0, 0, 0],
                (_, 6) => 1.5f32.to_le_bytes(),
                _ => [7, 0, 0, 0],
            };
            vec![(id, [i[0], i[1], kind, 0, v[0], v[1], v[2], v[3]])]
        }
        None => vec![],
    }
}

fn ack(ty: u8, ok: bool, expected: u32) -> RawFrame {
    let status: u16 = if ok {
        0
    } else {
        u16::from(OTA_STATUS_REFUSED) << 8
    };
    let e = (expected as u16).to_le_bytes();
    let data = if ok {
        [0; 8]
    } else {
        [e[0], e[1], 0, 0, 0, 0, 0, 0]
    };
    (ext_id(ty, status | u16::from(MOTOR), OTA_HOST_ID), data)
}

fn simulated_motor(
    sim: Arc<Mutex<Sim>>,
) -> impl FnMut(u32, &[u8; 8]) -> Vec<RawFrame> + Send + 'static {
    move |id, data| {
        let mut s = sim.lock().unwrap();
        if let Some(until) = s.erasing_until {
            if Instant::now() < until {
                s.backlog.push((id, *data));
                return vec![];
            }
            s.erasing_until = None;
            let mut out = vec![ack(TYPE_OTA_START, true, 0)];
            for (bid, bd) in std::mem::take(&mut s.backlog) {
                out.extend(respond(&mut s, bid, &bd));
            }
            out.extend(respond(&mut s, id, data));
            return out;
        }
        let mut out = std::mem::take(&mut s.held);
        out.extend(respond(&mut s, id, data));
        out
    }
}

fn respond(s: &mut Sim, id: u32, data: &[u8; 8]) -> Vec<RawFrame> {
    {
        let (ty, area, target) = split_id(id);
        if target != MOTOR {
            return vec![];
        }
        if !s.in_bootloader {
            return match ty {
                TYPE_GET_ID => vec![(ext_id(0, u16::from(MOTOR), GET_ID_REPLY_TARGET), UID)],
                TYPE_STOP => {
                    s.mode = 0;
                    let host = area as u8;
                    vec![(
                        ext_id(TYPE_FEEDBACK, u16::from(MOTOR), host),
                        [0x80, 0, 0x7F, 0xFF, 0x7F, 0xFF, 0x01, 0x2C],
                    )]
                }
                TYPE_PARA_READ => {
                    let index = u16::from_le_bytes([data[0], data[1]]);
                    param_frames(s.old_motor, index, area as u8)
                }
                TYPE_OTA_START => {
                    s.starts_seen += 1;
                    if s.ignore_start || *data != UID || area != u16::from(OTA_HOST_ID) {
                        return vec![];
                    }
                    // reset, back up, erase, then ack
                    s.in_bootloader = true;
                    s.flash = vec![0xFF; APP_REGION_LEN];
                    if let Some(d) = s.erase_for {
                        s.erasing_until = Some(Instant::now() + d);
                        return vec![];
                    }
                    vec![ack(TYPE_OTA_START, true, 0)]
                }
                _ => vec![],
            };
        }
        match ty {
            TYPE_OTA_START => {
                s.starts_in_loop += 1;
                if s.ack_every_start {
                    vec![ack(TYPE_OTA_START, true, 0)]
                } else {
                    vec![]
                }
            }
            TYPE_OTA_INFO => {
                let len = u32::from_le_bytes(data[0..4].try_into().unwrap());
                let packs = u32::from_le_bytes(data[4..8].try_into().unwrap());
                s.info = Some((len, packs));
                s.packcnt = 0;
                vec![ack(TYPE_OTA_INFO, true, 0)]
            }
            TYPE_OTA_DATA => {
                let idx = u32::from(area);
                if let Some(p) = s.lose_frame_once.iter().position(|&p| p == idx) {
                    s.lose_frame_once.remove(p);
                    return vec![];
                }
                if idx == s.packcnt {
                    let o = idx as usize * 8;
                    s.flash[o..o + 8].copy_from_slice(data);
                    s.packcnt += 1;
                    if let Some(p) = s.drop_reply_once.iter().position(|&p| p == idx) {
                        s.drop_reply_once.remove(p);
                        return vec![];
                    }
                    if let Some(p) = s.delay_reply_once.iter().position(|&p| p == idx) {
                        s.delay_reply_once.remove(p);
                        s.held.push(ack(TYPE_OTA_DATA, true, 0));
                        return vec![];
                    }
                    vec![ack(TYPE_OTA_DATA, true, 0)]
                } else {
                    let pc = s.packcnt;
                    vec![ack(TYPE_OTA_DATA, false, pc)]
                }
            }
            TYPE_OTA_END => {
                let n = u32::from_le_bytes(data[0..4].try_into().unwrap());
                if n == s.packcnt && n != 0 {
                    s.done = true;
                    s.in_bootloader = false;
                    vec![ack(TYPE_OTA_END, true, 0)]
                } else {
                    let pc = s.packcnt;
                    vec![ack(TYPE_OTA_END, false, pc)]
                }
            }
            _ => vec![],
        }
    }
}

fn fast_opts() -> OtaOptions {
    OtaOptions {
        start_timeout: Duration::from_millis(300),
        start_resend: Duration::from_millis(50),
        ack_timeout: Duration::from_millis(20),
        max_retries: 3,
        max_resumes: 20,
        end_timeout: Duration::from_millis(50),
    }
}

fn setup(sim: Sim) -> (MockTransport, Arc<Mutex<Sim>>) {
    let sim = Arc::new(Mutex::new(sim));
    let bus = MockTransport::new();
    bus.set_responder(simulated_motor(sim.clone()));
    (bus, sim)
}

fn flashed_matches(sim: &Sim, img: &FirmwareImage) -> bool {
    let padded = img.packet_count() as usize * 8;
    sim.flash[..img.len()] == *img.bytes()
        && sim.flash[img.len()..padded].iter().all(|&b| b == 0xFF)
        && sim.flash[padded..].iter().all(|&b| b == 0xFF)
}

#[test]
fn identifiers_match_the_specified_layout() {
    // start: type 11, host 0xFD, target motor 64; payload = UID
    assert_eq!(ota_start_frame(64, UID), (0x0B00_FD40, UID));
    // info: type 12; length then packet count, little endian
    assert_eq!(
        ota_info_frame(64, 49_348, 6169),
        (0x0C00_FD40, [0xC4, 0xC0, 0, 0, 0x19, 0x18, 0, 0])
    );
    // data: type 13; the data area is the packet index
    assert_eq!(
        ota_data_frame(64, 0x1234, [1, 2, 3, 4, 5, 6, 7, 8]).0,
        0x0D12_3440
    );
    // end: type 14, data area 0
    assert_eq!(
        ota_end_frame(64, 6169),
        (0x0E00_0040, [0x19, 0x18, 0, 0, 0, 0, 0, 0])
    );
    // type 0 and type 9 requests carry the host id in bits 8-15
    assert_eq!(get_id_request(1, 64), (0x0000_0140, [0; 8]));
    assert_eq!(
        para_read_request(1, 64, 0x1003),
        (0x0900_0140, [0x03, 0x10, 0, 0, 0, 0, 0, 0])
    );
    assert_eq!(stop_request(1, 64), (0x0400_0140, [0; 8]));
}

#[test]
fn replies_are_decoded_and_filtered() {
    // the bootloader answers host 0xFD with status << 8 | motor
    assert_eq!(
        parse_ota_reply(0x0B00_40FD, &[0; 8], TYPE_OTA_START, 64),
        Some(OtaReply::Accepted)
    );
    assert_eq!(
        parse_ota_reply(
            0x0D0F_40FD,
            &[0x34, 0x12, 0, 0, 0, 0, 0, 0],
            TYPE_OTA_DATA,
            64
        ),
        Some(OtaReply::Refused { expected: 0x1234 })
    );
    // other motor, other type, other host: not ours
    assert_eq!(
        parse_ota_reply(0x0D00_41FD, &[0; 8], TYPE_OTA_DATA, 64),
        None
    );
    assert_eq!(
        parse_ota_reply(0x0C00_40FD, &[0; 8], TYPE_OTA_DATA, 64),
        None
    );
    assert_eq!(
        parse_ota_reply(0x0D00_4001, &[0; 8], TYPE_OTA_DATA, 64),
        None
    );
    // type-0 reply: data = motor, target 0xFE
    assert_eq!(parse_get_id_reply(0x0000_40FE, &UID, 64), Some(UID));
    assert_eq!(parse_get_id_reply(0x0000_41FE, &UID, 64), None);
    // type-9 reply
    let c = parse_para_read_reply(
        0x0900_4001,
        &[0x03, 0x10, 0x0A, 2, b'1', b'.', b'2', b'.'],
        1,
        64,
    )
    .unwrap();
    assert_eq!(
        c,
        ParamChunk {
            index: 0x1003,
            kind: 0x0A,
            aux: 2,
            bytes: *b"1.2."
        }
    );
    assert_eq!(parse_para_read_reply(0x0900_4002, &[0; 8], 1, 64), None);
}

#[test]
fn versions_parse_and_order() {
    let v = FirmwareVersion::parse("1.2.1.5").unwrap();
    assert_eq!(v.to_string(), "1.2.1.5");
    assert!(FirmwareVersion::parse("1.2.0.0").unwrap() < MECHPOS_MIN_VERSION);
    assert!(FirmwareVersion::parse("1.2.1.10").unwrap() > MECHPOS_MIN_VERSION);
    for bad in ["", "1.2.1", "1.2.1.5.6", "1.2.x.5", "1.2..5", "1.2.1.256"] {
        assert_eq!(FirmwareVersion::parse(bad), None, "{bad:?}");
    }
}

#[test]
fn crc32_matches_zlib() {
    assert_eq!(crc32(b""), 0);
    assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
}

#[test]
fn image_validation() {
    let img = image(5000);
    assert_eq!(img.version(), FirmwareVersion([9, 8, 7, 6]));
    assert_eq!(img.build(), "Dec 15 2026 12:34:56");
    assert_eq!(img.packet_count(), 625);
    assert_eq!(img.known(), None);
    let odd = image(5003);
    assert_eq!(odd.packet_count(), 626);
    let last = odd.packet(625);
    assert_eq!(&last[..3], &odd.bytes()[5000..]);
    assert_eq!(&last[3..], &[0xFF; 5]);

    assert_eq!(FirmwareImage::parse(vec![]), Err(ImageError::Empty));
    assert!(matches!(
        FirmwareImage::parse(vec![0; 100]),
        Err(ImageError::TooShort { .. })
    ));
    assert!(matches!(
        FirmwareImage::parse(synthetic_image(MAX_IMAGE_LEN + 1)),
        Err(ImageError::TooLarge { .. })
    ));
    assert!(FirmwareImage::parse(synthetic_image(MAX_IMAGE_LEN)).is_ok());

    let mut b = synthetic_image(5000);
    b[0..4].copy_from_slice(&0x0800_0000u32.to_le_bytes());
    assert_eq!(
        FirmwareImage::parse(b),
        Err(ImageError::BadStackPointer(0x0800_0000))
    );

    // the ST-Link factory image starts with the bootloader's vector table
    let mut b = synthetic_image(5000);
    b[4..8].copy_from_slice(&0x0800_01D1u32.to_le_bytes());
    assert_eq!(
        FirmwareImage::parse(b),
        Err(ImageError::FactoryImage(0x0800_01D1))
    );
    // (the real one is 212 992 bytes, larger than the app area: still named as such)
    let mut b = synthetic_image(212_992);
    b[4..8].copy_from_slice(&0x0800_01D1u32.to_le_bytes());
    assert_eq!(
        FirmwareImage::parse(b),
        Err(ImageError::FactoryImage(0x0800_01D1))
    );

    let mut b = synthetic_image(5000);
    b[4..8].copy_from_slice(&0x0800_2210u32.to_le_bytes()); // not Thumb
    assert!(matches!(
        FirmwareImage::parse(b),
        Err(ImageError::BadResetVector { .. })
    ));
    let mut b = synthetic_image(5000);
    b[4..8].copy_from_slice(&0x0800_9001u32.to_le_bytes()); // beyond the image
    assert!(matches!(
        FirmwareImage::parse(b),
        Err(ImageError::BadResetVector { .. })
    ));

    let mut b = synthetic_image(5000);
    b[VERSION_BLOCK_OFFSET..VERSION_BLOCK_OFFSET + 7].copy_from_slice(b"garbage");
    assert_eq!(FirmwareImage::parse(b), Err(ImageError::NoVersion));

    let mut b = synthetic_image(5000);
    b[VERSION_BLOCK_OFFSET + 0x14] = 5;
    assert!(matches!(
        FirmwareImage::parse(b),
        Err(ImageError::VersionTagMismatch { .. })
    ));
}

/// The official images, when available locally (they are Xiaomi's, not in this repo):
/// `CYBERGEAR_FW_DIR=/path/to/dir cargo test -- --ignored official_images`.
#[test]
#[ignore]
fn official_images_are_recognised() {
    let dir = std::env::var("CYBERGEAR_FW_DIR").expect("CYBERGEAR_FW_DIR");
    for k in KNOWN_IMAGES {
        let bytes = std::fs::read(std::path::Path::new(&dir).join(k.file_name)).unwrap();
        let img = FirmwareImage::parse(bytes).unwrap();
        assert_eq!(img.version(), k.version);
        assert_eq!(to_hex(&img.sha256()), k.sha256);
        assert_eq!(img.known(), Some(k));
    }
}

/// The known bootloader is the one in Xiaomi's factory image (block at 0x800:
/// tag, date string at 0x810, time string at 0x820).
#[test]
#[ignore]
fn known_bootloader_matches_the_factory_image() {
    let dir = std::env::var("CYBERGEAR_FW_DIR").expect("CYBERGEAR_FW_DIR");
    let fac =
        std::fs::read(std::path::Path::new(&dir).join("MCU_Motor_FAC_V1.2.0.0_20230717164815.bin"))
            .unwrap();
    let block: [u8; 16] = fac[0x800..0x810].try_into().unwrap();
    let (v, tag) = decode_version_field(&block);
    let k = &KNOWN_BOOTLOADERS[0];
    assert_eq!(v, k.version.to_string());
    assert_eq!(tag.unwrap().stamp, Some(k.stamp));
    let date: [u8; 16] = fac[0x810..0x820].try_into().unwrap();
    let time: [u8; 16] = fac[0x820..0x830].try_into().unwrap();
    let build = format!(
        "{} {}",
        decode_version_field(&date).0,
        decode_version_field(&time).0
    );
    assert_eq!(build, k.build);
}

#[test]
fn reads_uid_and_version_strings() {
    let (mut bus, _sim) = setup(Sim::default());
    assert_eq!(
        read_uid(&mut bus, HOST, MOTOR, Duration::from_millis(200)).unwrap(),
        UID
    );
    let v = read_param_string(
        &mut bus,
        HOST,
        MOTOR,
        index::APP_CODE_VERSION,
        Duration::from_millis(200),
    )
    .unwrap();
    assert_eq!(v, "1.2.0.0");
    let info = read_firmware_info(&mut bus, HOST, MOTOR, Duration::from_millis(200)).unwrap();
    assert_eq!(info.uid, UID);
    assert_eq!(info.app_version.as_deref(), Some("1.2.0.0"));
    // 0x1000 is the bootloader's binary tag, not a string ("V" as a C string)
    assert_eq!(info.boot_version.as_deref(), Some("0.1.5.1"));
    assert_eq!(info.boot_build.as_deref(), Some("Jul  6 2023 15:34:21"));
    assert_eq!(
        info.boot_tag.unwrap().stamp.unwrap().to_string(),
        "2023-07-06 15:34:21"
    );
    assert_eq!(info.app_build.as_deref(), Some("Jul  6 2023 17:39:14"));
    assert_eq!(info.supports_mechpos(), Some(false));
    // the factory image's bootloader and app 1.2.0.0: everything verified
    assert_eq!(info.known_bootloader(), Some(&KNOWN_BOOTLOADERS[0]));
    assert_eq!(info.ota_risks(), vec![]);
}

#[test]
fn the_users_old_motor_is_not_verified() {
    let (mut bus, _sim) = setup(Sim {
        old_motor: true,
        ..Sim::default()
    });
    let info = read_firmware_info(&mut bus, HOST, MOTOR, Duration::from_millis(200)).unwrap();
    assert_eq!(info.app_version.as_deref(), Some("0.3.3.2"));
    assert_eq!(info.app_build.as_deref(), Some("Nov  2 2022 17:49:31"));
    assert_eq!(info.boot_version.as_deref(), Some("0.1.5.1"));
    assert_eq!(info.boot_build.as_deref(), Some("Oct 11 2022 17:49:55"));
    assert_eq!(info.known_bootloader(), None);
    let risks = info.ota_risks();
    assert_eq!(
        risks,
        vec![
            OtaRisk::BootloaderUnverified {
                version: "0.1.5.1".into(),
                build: Some("Oct 11 2022 17:49:55".into()),
            },
            OtaRisk::AppUnverified {
                version: Some("0.3.3.2".into())
            },
        ]
    );
    let text = risks[0].to_string();
    assert!(
        text.contains("Oct 11 2022") && text.contains("Jul  6 2023 15:34:21"),
        "{text}"
    );
    assert!(risks[1].to_string().contains("0.3.3.2"));
}

#[test]
fn same_tag_with_another_build_string_is_not_the_known_bootloader() {
    let mut info = FirmwareInfo {
        uid: UID,
        app_version: Some("1.2.1.5".into()),
        app_build: None,
        boot_version: Some("0.1.5.1".into()),
        boot_tag: VersionTag::parse(&FACTORY_BOOT_TAG),
        boot_build: Some("Jul  6 2023 15:34:21".into()),
    };
    assert!(info.known_bootloader().is_some());
    info.boot_build = Some("Jul  6 2023 15:34:22".into());
    assert!(info.known_bootloader().is_none());
    info.boot_build = Some("Jul  6 2023 15:34:21".into());
    info.boot_tag = VersionTag::parse(&OLD_BOOT_TAG);
    assert!(info.known_bootloader().is_none());
    // no bootloader read at all
    info.boot_version = None;
    info.boot_tag = None;
    assert_eq!(info.ota_risks(), vec![OtaRisk::BootloaderUnknown]);
}

#[test]
fn version_fields_decode_as_tag_or_text() {
    // the factory bootloader block: 'V' 0.1.5.1, 2023-07-06 15:34:21
    let (v, tag) = decode_version_field(&FACTORY_BOOT_TAG);
    assert_eq!(v, "0.1.5.1");
    let tag = tag.unwrap();
    assert_eq!(tag.version, FirmwareVersion([0, 1, 5, 1]));
    assert_eq!(tag.to_string(), "0.1.5.1 (tag stamp 2023-07-06 15:34:21)");
    // the app's tag at 0x810 of 1.2.1.5 (AppGitVersion)
    let app = [
        b'V', 1, 2, 1, 5, 0x07, 0xE7, 0x0B, 0x16, 0x10, 0x22, 0x0E, 0, 0, 0, 0,
    ];
    assert_eq!(
        VersionTag::parse(&app).unwrap().to_string(),
        "1.2.1.5 (tag stamp 2023-11-22 16:34:14)"
    );
    // a text version stays text, including one starting with 'V'
    assert_eq!(
        decode_version_field(&pad16(b"0.3.3.2")),
        ("0.3.3.2".into(), None)
    );
    assert_eq!(
        decode_version_field(&pad16(b"V1.2.3")),
        ("V1.2.3".into(), None)
    );
    // a tag without a plausible date keeps its version
    let t = VersionTag::parse(&[b'V', 0, 1, 5, 1, 0xFF, 0xFF, 0, 0, 0, 0, 0]).unwrap();
    assert_eq!((t.version, t.stamp), (FirmwareVersion([0, 1, 5, 1]), None));
    assert_eq!(VersionTag::parse(b"V\0\x01"), None);
}

#[test]
fn raw_reads_return_every_frame() {
    let (mut bus, _sim) = setup(Sim::default());
    let w = Duration::from_millis(100);
    let c = read_param_raw(&mut bus, HOST, MOTOR, index::BOOT_CODE_VERSION, w).unwrap();
    assert_eq!(c.len(), 4);
    assert_eq!(c[0].to_bytes(), [0x00, 0x10, 0x0A, 0, b'V', 0, 1, 5]);
    assert_eq!(c[1].to_bytes(), [0x00, 0x10, 0x0A, 1, 1, 0x07, 0xE7, 7]);
    // config table: one frame per entry, kinds as in 1.2.x
    let id = read_param_raw(&mut bus, HOST, MOTOR, 0x200A, w).unwrap();
    assert_eq!(id.len(), 1);
    assert_eq!(
        (id[0].kind, decode_param_value(id[0].kind, id[0].bytes)),
        (0, "64".into())
    );
    // unanswered index: nothing, after one request
    let n = bus.sent().len();
    assert!(
        read_param_raw(&mut bus, HOST, MOTOR, 0x7777, Duration::from_millis(30))
            .unwrap()
            .is_empty()
    );
    assert_eq!(bus.sent().len(), n + 1);
}

#[test]
fn param_values_decode_by_kind() {
    assert_eq!(decode_param_value(0, [64, 9, 9, 9]), "64");
    assert_eq!(decode_param_value(1, [0xFF, 0, 0, 0]), "-1");
    assert_eq!(decode_param_value(2, [0x34, 0x12, 9, 9]), "4660");
    assert_eq!(decode_param_value(3, [0xFE, 0xFF, 0, 0]), "-2");
    assert_eq!(decode_param_value(4, 100_000u32.to_le_bytes()), "100000");
    assert_eq!(decode_param_value(5, (-5i32).to_le_bytes()), "-5");
    assert_eq!(decode_param_value(6, 7.75f32.to_le_bytes()), "7.75");
    assert!(decode_param_value(0x0B, [1, 2, 3, 4]).contains("01020304"));
}

#[test]
fn old_firmware_without_type_9_still_reports_the_uid() {
    let bus = MockTransport::new();
    bus.set_responder(|id, _| {
        let (ty, _, target) = split_id(id);
        if ty == TYPE_GET_ID && target == MOTOR {
            vec![(ext_id(0, u16::from(MOTOR), GET_ID_REPLY_TARGET), UID)]
        } else {
            vec![]
        }
    });
    let mut b = bus.clone();
    let info = read_firmware_info(&mut b, HOST, MOTOR, Duration::from_millis(50)).unwrap();
    assert_eq!(info.uid, UID);
    assert_eq!(info.app_version, None);
    assert_eq!(info.supports_mechpos(), None);
    // no other parameter read was attempted once 0x1003 went unanswered
    let reads: Vec<u16> = bus
        .sent()
        .iter()
        .filter(|(id, _)| split_id(*id).0 == TYPE_PARA_READ)
        .map(|(_, d)| u16::from_le_bytes([d[0], d[1]]))
        .collect();
    assert!(reads.iter().all(|&i| i == index::APP_CODE_VERSION));
}

#[test]
fn no_motor_times_out() {
    let mut bus = MockTransport::new();
    assert!(matches!(
        read_uid(&mut bus, HOST, MOTOR, Duration::from_millis(30)),
        Err(FirmwareError::Timeout { .. })
    ));
    assert!(matches!(
        stop_confirmed(&mut bus, HOST, MOTOR, Duration::from_millis(30)),
        Err(FirmwareError::Timeout { .. })
    ));
}

#[test]
fn stop_waits_for_reset_mode() {
    let bus = MockTransport::new();
    let n = Arc::new(Mutex::new(0));
    let n2 = n.clone();
    bus.set_responder(move |id, _| {
        let mut n = n2.lock().unwrap();
        *n += 1;
        // first answer still reports Run mode (0b10 in bits 22-23), then Reset
        let flags = if *n == 1 { 0x80 } else { 0x00 };
        let _ = id;
        vec![(
            ext_id(TYPE_FEEDBACK, (flags << 8) | u16::from(MOTOR), HOST),
            [0x80, 0, 0x7F, 0xFF, 0x7F, 0xFF, 0x01, 0x2C],
        )]
    });
    let mut b = bus.clone();
    let f = stop_confirmed(&mut b, HOST, MOTOR, Duration::from_millis(500)).unwrap();
    assert_eq!(f.mode, ModeStatus::Reset);
    assert_eq!(bus.sent().len(), 2);

    // a motor that stays in Run mode is reported as such
    let bus = MockTransport::new();
    bus.set_responder(|_, _| {
        vec![(
            ext_id(TYPE_FEEDBACK, 0x8000 | u16::from(MOTOR), HOST),
            [0; 8],
        )]
    });
    let mut b = bus.clone();
    assert!(matches!(
        stop_confirmed(&mut b, HOST, MOTOR, Duration::from_millis(60)),
        Err(FirmwareError::NotStopped {
            mode: ModeStatus::Run
        })
    ));
}

#[test]
fn full_update_writes_the_image_in_order() {
    let img = image(5003);
    let (mut bus, sim) = setup(Sim::default());
    let abort = AtomicBool::new(false);
    let mut events = vec![];
    let report = flash_image(&mut bus, MOTOR, UID, &img, &fast_opts(), &abort, |e| {
        events.push(e)
    })
    .unwrap();
    let s = sim.lock().unwrap();
    assert!(s.done);
    assert_eq!(s.info, Some((5003, 626)));
    assert!(flashed_matches(&s, &img));
    assert_eq!(report.packets, 626);
    assert_eq!(report.retries, 0);
    assert_eq!(report.resumes, 0);
    assert_eq!(events.first(), Some(&OtaEvent::StartSent));
    assert!(matches!(events[1], OtaEvent::BootloaderReady { .. }));
    assert_eq!(
        events[2],
        OtaEvent::InfoAccepted {
            len: 5003,
            packets: 626
        }
    );
    assert_eq!(events.last(), Some(&OtaEvent::Finished));
    assert!(events.contains(&OtaEvent::Progress {
        done: 626,
        total: 626
    }));

    // the exchange on the wire: start, info, 626 data frames in order, end
    let sent = bus.sent();
    assert_eq!(sent[0], ota_start_frame(MOTOR, UID));
    assert_eq!(sent[1], ota_info_frame(MOTOR, 5003, 626));
    for (k, f) in sent[2..628].iter().enumerate() {
        assert_eq!(*f, ota_data_frame(MOTOR, k as u16, img.packet(k as u32)));
    }
    assert_eq!(sent[628], ota_end_frame(MOTOR, 626));
    assert_eq!(sent.len(), 629);
}

#[test]
fn lost_reply_is_recovered_by_the_bootloaders_resume_index() {
    let img = image(4096);
    let (mut bus, sim) = setup(Sim {
        drop_reply_once: vec![10, 200],
        ..Sim::default()
    });
    let abort = AtomicBool::new(false);
    let mut events = vec![];
    let report = flash_image(&mut bus, MOTOR, UID, &img, &fast_opts(), &abort, |e| {
        events.push(e)
    })
    .unwrap();
    let s = sim.lock().unwrap();
    assert!(s.done);
    assert!(flashed_matches(&s, &img));
    // packet 10 was written but its ack lost: the resend is refused with "expect 11"
    assert!(events.contains(&OtaEvent::Resume {
        at: 10,
        expected: 11
    }));
    assert_eq!(report.retries, 2);
    assert_eq!(report.resumes, 2);
}

#[test]
fn lost_frame_is_resent() {
    let img = image(4096);
    let (mut bus, sim) = setup(Sim {
        lose_frame_once: vec![0, 77],
        ..Sim::default()
    });
    let abort = AtomicBool::new(false);
    let report = flash_image(&mut bus, MOTOR, UID, &img, &fast_opts(), &abort, |_| {}).unwrap();
    let s = sim.lock().unwrap();
    assert!(s.done);
    assert!(flashed_matches(&s, &img));
    assert_eq!(report.retries, 2);
    assert_eq!(report.resumes, 0);
}

#[test]
fn start_ignored_by_the_app_times_out_in_the_start_stage() {
    let img = image(4096);
    let (mut bus, sim) = setup(Sim {
        ignore_start: true,
        ..Sim::default()
    });
    let abort = AtomicBool::new(false);
    let err = flash_image(&mut bus, MOTOR, UID, &img, &fast_opts(), &abort, |_| {}).unwrap_err();
    assert_eq!(err.stage(), Some(OtaStage::Start));
    let s = sim.lock().unwrap();
    assert!(!s.in_bootloader);
    // re-sent every start_resend (50 ms) for start_timeout (300 ms)
    assert!((4..=8).contains(&s.starts_seen), "{}", s.starts_seen);
}

#[test]
fn wrong_uid_is_ignored_by_the_app() {
    let img = image(4096);
    let (mut bus, sim) = setup(Sim::default());
    let abort = AtomicBool::new(false);
    let err = flash_image(&mut bus, MOTOR, [0; 8], &img, &fast_opts(), &abort, |_| {}).unwrap_err();
    assert!(matches!(
        err,
        FirmwareError::NoAck {
            stage: OtaStage::Start,
            ..
        }
    ));
    assert!(!sim.lock().unwrap().in_bootloader);
}

#[test]
fn abort_stops_between_frames_and_reports_the_stage() {
    let img = image(4096);
    let (mut bus, sim) = setup(Sim::default());
    let abort = AtomicBool::new(false);
    let err = flash_image(&mut bus, MOTOR, UID, &img, &fast_opts(), &abort, |e| {
        if e == (OtaEvent::Progress {
            done: 50,
            total: 512,
        }) {
            abort.store(true, Ordering::SeqCst);
        }
    })
    .unwrap_err();
    assert!(matches!(
        err,
        FirmwareError::Aborted {
            stage: OtaStage::Data { packet: 50 }
        }
    ));
    assert!(err.stage().unwrap().app_may_be_erased());
    let s = sim.lock().unwrap();
    assert!(s.in_bootloader);
    assert!(!s.done);

    // aborted before anything is sent: nothing on the wire
    let (mut bus, _sim) = setup(Sim::default());
    let abort = AtomicBool::new(true);
    let err = flash_image(&mut bus, MOTOR, UID, &img, &fast_opts(), &abort, |_| {}).unwrap_err();
    assert!(matches!(
        err,
        FirmwareError::Aborted {
            stage: OtaStage::Prepare
        }
    ));
    assert!(!err.stage().unwrap().app_may_be_erased());
    assert!(bus.sent().is_empty());
}

#[test]
fn bootloader_going_silent_mid_transfer_is_reported() {
    let img = image(4096);
    let sim = Arc::new(Mutex::new(Sim::default()));
    let bus = MockTransport::new();
    let mut inner = simulated_motor(sim.clone());
    bus.set_responder(move |id, d| {
        let (ty, area, _) = split_id(id);
        if ty == TYPE_OTA_DATA && area >= 100 {
            vec![]
        } else {
            inner(id, d)
        }
    });
    let mut b = bus.clone();
    let abort = AtomicBool::new(false);
    let err = flash_image(&mut b, MOTOR, UID, &img, &fast_opts(), &abort, |_| {}).unwrap_err();
    assert!(matches!(
        err,
        FirmwareError::NoAck {
            stage: OtaStage::Data { packet: 100 },
            attempts: 4
        }
    ));
}

#[test]
fn absurd_resume_index_is_rejected() {
    let img = image(4096);
    let sim = Arc::new(Mutex::new(Sim::default()));
    let bus = MockTransport::new();
    let mut inner = simulated_motor(sim.clone());
    bus.set_responder(move |id, d| {
        let (ty, area, _) = split_id(id);
        if ty == TYPE_OTA_DATA && area == 5 {
            vec![ack(TYPE_OTA_DATA, false, 9999)]
        } else {
            inner(id, d)
        }
    });
    let mut b = bus.clone();
    let abort = AtomicBool::new(false);
    let err = flash_image(&mut b, MOTOR, UID, &img, &fast_opts(), &abort, |_| {}).unwrap_err();
    assert!(matches!(
        err,
        FirmwareError::BadResume {
            expected: 9999,
            packets: 512,
            ..
        }
    ));
}

#[test]
fn refused_end_is_reported() {
    let img = image(4096);
    let sim = Arc::new(Mutex::new(Sim::default()));
    let bus = MockTransport::new();
    let mut inner = simulated_motor(sim.clone());
    bus.set_responder(move |id, d| {
        let (ty, _, _) = split_id(id);
        if ty == TYPE_OTA_END {
            vec![ack(TYPE_OTA_END, false, 255)]
        } else {
            inner(id, d)
        }
    });
    let mut b = bus.clone();
    let abort = AtomicBool::new(false);
    let err = flash_image(&mut b, MOTOR, UID, &img, &fast_opts(), &abort, |_| {}).unwrap_err();
    assert!(matches!(
        err,
        FirmwareError::Refused {
            stage: OtaStage::End,
            expected: 255
        }
    ));
}

#[test]
fn recovery_resends_start_until_the_bootloader_answers() {
    // the motor is off at first (no answer, transmit queue full), then powers up
    let img = image(4096);
    let sim = Arc::new(Mutex::new(Sim {
        ignore_start: true,
        ..Sim::default()
    }));
    let bus = MockTransport::new();
    let mut inner = simulated_motor(sim.clone());
    let starts = Arc::new(Mutex::new(0u32));
    let s2 = starts.clone();
    let sim2 = sim.clone();
    bus.set_responder(move |id, d| {
        if split_id(id).0 == TYPE_OTA_START {
            let mut n = s2.lock().unwrap();
            *n += 1;
            if *n == 5 {
                // bootloader listening at power-up: accepts any start
                sim2.lock().unwrap().ignore_start = false;
                return inner(id, &UID);
            }
        }
        inner(id, d)
    });
    bus.fail_next_send(TransportError::TxQueueFull); // the first send must succeed though
    let mut b = bus.clone();
    let abort = AtomicBool::new(false);
    let opts = OtaOptions {
        start_resend: Duration::from_millis(2),
        ..fast_opts()
    };
    // the very first send failing is a real error (bad interface, ...)
    assert!(matches!(
        flash_image(&mut b, MOTOR, [0; 8], &img, &opts, &abort, |_| {}),
        Err(FirmwareError::Transport {
            stage: Some(OtaStage::Start),
            source: TransportError::TxQueueFull
        })
    ));
    let mut b = bus.clone();
    let report = flash_image(&mut b, MOTOR, [0; 8], &img, &opts, &abort, |_| {}).unwrap();
    assert_eq!(report.packets, 512);
    assert!(sim.lock().unwrap().done);
}

#[test]
fn ack_later_than_the_ack_timeout_does_not_misalign_the_transfer() {
    // The ack of packet 10 arrives after the timeout, just before the
    // bootloader's refusal of the re-sent packet 10 ("expect 11"). Taking that
    // refusal as the reply to packet 11 would shift every later reply by one
    // (one resume per packet until the resume limit).
    let img = image(4096);
    let (mut bus, sim) = setup(Sim {
        delay_reply_once: vec![10, 300],
        ..Sim::default()
    });
    let abort = AtomicBool::new(false);
    let report = flash_image(&mut bus, MOTOR, UID, &img, &fast_opts(), &abort, |_| {}).unwrap();
    let s = sim.lock().unwrap();
    assert!(s.done);
    assert!(flashed_matches(&s, &img));
    assert_eq!(report.retries, 2);
    assert_eq!(report.resumes, 0, "stale refusals are not resumes");
    // each delayed packet was sent twice, every other one once
    let data_frames = bus
        .sent()
        .iter()
        .filter(|(id, _)| split_id(*id).0 == TYPE_OTA_DATA)
        .count();
    assert_eq!(data_frames, 512 + 2);
}

#[test]
fn start_frames_queued_during_the_erase_are_harmless() {
    // `start` is re-sent every start_resend while the bootloader erases; those
    // frames reach it afterwards (ignored by the real one, acknowledged by a
    // hypothetical one: neither may disturb info or data).
    for ack_every_start in [false, true] {
        let img = image(4096);
        let (mut bus, sim) = setup(Sim {
            erase_for: Some(Duration::from_millis(120)),
            ack_every_start,
            ..Sim::default()
        });
        let abort = AtomicBool::new(false);
        let opts = OtaOptions {
            start_resend: Duration::from_millis(15),
            ..fast_opts()
        };
        let mut events = vec![];
        let report = flash_image(&mut bus, MOTOR, UID, &img, &opts, &abort, |e| {
            events.push(e)
        })
        .unwrap();
        let s = sim.lock().unwrap();
        assert!(s.done, "ack_every_start {ack_every_start}");
        assert!(flashed_matches(&s, &img));
        assert!(s.starts_in_loop >= 3, "{}", s.starts_in_loop);
        assert_eq!(report.retries, 0);
        assert_eq!(report.resumes, 0);
        let ready = events
            .iter()
            .find_map(|e| match e {
                OtaEvent::BootloaderReady { elapsed } => Some(*elapsed),
                _ => None,
            })
            .unwrap();
        assert!(ready >= Duration::from_millis(120), "{ready:?}");
    }
}

#[test]
fn a_briefly_full_transmit_queue_mid_transfer_is_retried() {
    let img = image(4096);
    let (bus, sim) = setup(Sim::default());
    let abort = AtomicBool::new(false);
    let mut b = bus.clone();
    let report = flash_image(&mut b, MOTOR, UID, &img, &fast_opts(), &abort, |e| {
        if e == (OtaEvent::Progress {
            done: 50,
            total: 512,
        }) {
            bus.fail_next_send(TransportError::TxQueueFull);
            bus.fail_next_send(TransportError::TxQueueFull);
        }
    })
    .unwrap();
    let s = sim.lock().unwrap();
    assert!(s.done);
    assert!(flashed_matches(&s, &img));
    assert_eq!(report.packets, 512);
}

#[test]
fn transport_error_mid_transfer_names_the_stage() {
    // send failure (interface down) during the data stage
    let img = image(4096);
    let (bus, sim) = setup(Sim::default());
    let abort = AtomicBool::new(false);
    let mut b = bus.clone();
    let err = flash_image(&mut b, MOTOR, UID, &img, &fast_opts(), &abort, |e| {
        if e == (OtaEvent::Progress {
            done: 50,
            total: 512,
        }) {
            bus.fail_next_send(TransportError::Io(std::io::Error::other("ENETDOWN")));
        }
    })
    .unwrap_err();
    assert!(matches!(
        err,
        FirmwareError::Transport {
            stage: Some(OtaStage::Data { packet: 50 }),
            source: TransportError::Io(_)
        }
    ));
    assert!(err.stage().unwrap().app_may_be_erased());
    assert!(
        err.to_string()
            .starts_with("stage data (packet 50): CAN transport:"),
        "{err}"
    );
    assert!(sim.lock().unwrap().in_bootloader);

    // a transmit queue that stays full is given up on, with the stage
    let (bus, _sim) = setup(Sim::default());
    let mut b = bus.clone();
    let err = flash_image(&mut b, MOTOR, UID, &img, &fast_opts(), &abort, |e| {
        if matches!(e, OtaEvent::BootloaderReady { .. }) {
            for _ in 0..=TX_QUEUE_FULL_RETRIES {
                bus.fail_next_send(TransportError::TxQueueFull);
            }
        }
    })
    .unwrap_err();
    assert!(matches!(
        err,
        FirmwareError::Transport {
            stage: Some(OtaStage::Info),
            source: TransportError::TxQueueFull
        }
    ));

    // bus-off read while waiting for the end ack
    let (bus, _sim) = setup(Sim::default());
    let mut b = bus.clone();
    let err = flash_image(&mut b, MOTOR, UID, &img, &fast_opts(), &abort, |e| {
        if e == (OtaEvent::Progress {
            done: 512,
            total: 512,
        }) {
            bus.fail_next_send(TransportError::BusOff);
        }
    })
    .unwrap_err();
    assert_eq!(err.stage(), Some(OtaStage::End));

    // outside an update a transport error has no stage
    let mut bus = MockTransport::new();
    bus.fail_next_send(TransportError::BusOff);
    let err = read_uid(&mut bus, HOST, MOTOR, Duration::from_millis(30)).unwrap_err();
    assert!(matches!(
        err,
        FirmwareError::Transport {
            stage: None,
            source: TransportError::BusOff
        }
    ));
    assert_eq!(err.stage(), None);
}

#[test]
fn sha256_identifies_the_known_images() {
    assert_eq!(
        to_hex(&sha256(b"abc")),
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
    );
    let img = image(5000);
    assert_eq!(img.sha256(), sha256(img.bytes()));
    let entry = |sha: &'static str| KnownImage {
        file_name: "x.bin",
        version: img.version(),
        len: img.len(),
        crc32: img.crc32(),
        sha256: sha,
    };
    let hex: &'static str = Box::leak(to_hex(&img.sha256()).into_boxed_str());
    assert!(img.matches(&entry(hex)));
    assert!(img.matches(&entry(Box::leak(hex.to_uppercase().into_boxed_str()))));
    // same length and CRC-32, other SHA-256: not that image
    assert!(!img.matches(&entry(
        "0000000000000000000000000000000000000000000000000000000000000000"
    )));
}

/// A motor answering type 9 with the chunks of `s`: in the order `first` to
/// the first request, in order afterwards.
fn string_param_bus(s: &'static [u8; 16], first: Vec<u8>) -> MockTransport {
    let bus = MockTransport::new();
    let mut calls = 0;
    bus.set_responder(move |id, d| {
        let (ty, area, target) = split_id(id);
        if ty != TYPE_PARA_READ || target != MOTOR {
            return vec![];
        }
        calls += 1;
        let order = if calls == 1 {
            first.clone()
        } else {
            vec![0, 1, 2, 3]
        };
        order
            .into_iter()
            .map(|k| {
                let c = &s[k as usize * 4..k as usize * 4 + 4];
                (
                    ext_id(TYPE_PARA_READ, u16::from(MOTOR), area as u8),
                    [d[0], d[1], PARAM_KIND_STRING, k, c[0], c[1], c[2], c[3]],
                )
            })
            .collect()
    });
    bus
}

#[test]
fn string_chunks_are_placed_by_their_index() {
    let s = b"Nov 22 2023\0\0\0\0\0";
    // the tail of an earlier (timed-out) answer, then the real one
    let mut bus = string_param_bus(s, vec![2, 3, 0, 1, 2, 3]);
    let v = read_param_string(&mut bus, HOST, MOTOR, 0x1005, Duration::from_millis(500)).unwrap();
    assert_eq!(v, "Nov 22 2023");
    assert_eq!(bus.sent().len(), 1);
    // out of sequence: discarded, the request is repeated
    let mut bus = string_param_bus(s, vec![0, 2, 1, 3]);
    let v = read_param_string(&mut bus, HOST, MOTOR, 0x1005, Duration::from_millis(500)).unwrap();
    assert_eq!(v, "Nov 22 2023");
    assert_eq!(bus.sent().len(), 2);
}
