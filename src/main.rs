//! A bluetooth scanner built using Embassy and trouBLE.

#![no_std]
#![no_main]

#![feature(str_from_utf16_endian)]

extern crate alloc;

use core::cell::RefCell;

use bt_hci::{cmd::le::LeSetScanParams, cmd::le::LeSetExtScanParams, controller::ControllerCmdSync};
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_time::{Duration, Timer};
use esp_alloc as _;
use esp_backtrace as _;
use esp_hal::{clock::CpuClock, timer::timg::TimerGroup};
use esp_radio::ble::controller::BleConnector;
use heapless::Deque;
use log::info;
use static_cell::StaticCell;
use trouble_host::prelude::*;

use esp_println::{print, println};

use alloc::string::String;
use alloc::str::from_utf8;

use core::mem::transmute;

esp_bootloader_esp_idf::esp_app_desc!();

#[esp_rtos::main]
async fn main(_s: Spawner) {
    esp_println::logger::init_logger_from_env();
    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));

    esp_alloc::heap_allocator!(size: 72 * 1024);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(
        timg0.timer0
    );

    static RADIO: StaticCell<esp_radio::Controller<'static>> = StaticCell::new();
    let radio = RADIO.init(esp_radio::init().unwrap());

    let bluetooth = peripherals.BT;
    let connector = BleConnector::new(radio, bluetooth, Default::default()).unwrap();
    let controller: ExternalController<_, 1> = ExternalController::new(connector);

    ble_scanner_run(controller).await;
}

/// Max number of connections
const CONNECTIONS_MAX: usize = 1;
const L2CAP_CHANNELS_MAX: usize = 1;

async fn ble_scanner_run<C>(controller: C)
where
    C: Controller + ControllerCmdSync<LeSetScanParams> + ControllerCmdSync<LeSetExtScanParams>,
{
    // Using a fixed "random" address can be useful for testing. In real scenarios, one would
    // use e.g. the MAC 6 byte array as the address (how to get that varies by the platform).
    let address: Address = Address::random([0xff, 0x8f, 0x1b, 0x05, 0xe4, 0xff]);

    info!("Our address = {:?}", address);

    let mut resources: HostResources<DefaultPacketPool, CONNECTIONS_MAX, L2CAP_CHANNELS_MAX> =
        HostResources::new();
    let stack = trouble_host::new(controller, &mut resources).set_random_address(address);

    let Host {
        central,
        mut runner,
        ..
    } = stack.build();

    let printer = Printer {
        seen: RefCell::new(Deque::new()),
    };
    let mut scanner = Scanner::new(central);
    let _ = join(runner.run_with_handler(&printer), async {
        let mut config = ScanConfig::default();
        config.active = true;
        config.phys = PhySet::M1M2Coded;
        config.interval = Duration::from_secs(1);
        config.window = Duration::from_secs(1);
        let mut _session = scanner.scan(&config).await.unwrap();
        // Scan forever
        loop {
            Timer::after(Duration::from_secs(1)).await;
            // session.next();
        }
    })
    .await;
}

struct Printer {
    seen: RefCell<Deque<(BdAddr, Option<String>), 128>>,
}

/// 从 BLE 广播数据中提取设备名称
fn extract_name_from_ad_data(data: &[u8]) -> Option<String> {
    let mut i = 0;
    while i < data.len() {
        let len = data[i] as usize;
        if len == 0 || i + len >= data.len() {
            break;
        }

        let ad_type = data[i + 1];
        let value = &data[i + 2..i + 1 + len];

        match ad_type {
            0x08 | 0x09 => {
                // 0x08 = Shortened Local Name
                // 0x09 = Complete Local Name
                return String::from_utf8(value.to_vec()).ok();
            }
            _ => {}
        }

        i += 1 + len; // 移动到下一个 AD Structure
    }
    None
}

impl EventHandler for Printer {
    fn on_ext_adv_reports(&self, mut it: LeExtAdvReportsIter<'_>) {
        let mut seen = self.seen.borrow_mut();
        while let Some(Ok(report)) = it.next() {
            match seen.iter_mut().find(|b| b.0.raw() == report.addr.raw()) {
                None => {
                    print!("discovered(ext): ");
                    let mut first_part = true;
                    for x in report.addr.raw() {
                        if first_part {
                            first_part = false;
                        } else {
                            print!(":");
                        }
                        print!("{x:02X}");
                    }
                    // if let Ok(x) = String::from_utf16be(report.data) {
                    //     print!(" {x}");
                    // } else {
                    //     print!(" {}", String::from_utf8_lossy(report.data));
                    // }
                    let device_name = extract_name_from_ad_data(report.data);
                    if let Some(ref x) = device_name {
                        print!(" [{x}]");
                    }
                    println!();
                    print!("\n#(ext)data(len={})", report.data.len());
                    for x in report.data {
                        print!(" {x:02X}");
                    }
                    println!();
                    if seen.is_full() {
                        seen.pop_front();
                    }
                    seen.push_back((report.addr, device_name)).unwrap();

                }
                Some((_, name)) if name.is_none() => {
                    let device_name = extract_name_from_ad_data(report.data);
                    if let Some(x) = device_name {
                        print!("(ext)");
                        let mut first_part = true;
                        for x in report.addr.raw() {
                            if first_part {
                                first_part = false;
                            } else {
                                print!(":");
                            }
                            print!("{x:02X}");
                        }
                        println!(" [{x}]");
                        print!("\n#(ext)data(len={})", report.data.len());
                        for x in report.data {
                            print!(" {x:02X}");
                        }
                        println!();
                        *name = Some(x);
                    }

                }
                _ => {}
            }
        }
    }
    fn on_adv_reports(&self, mut it: LeAdvReportsIter<'_>) {
        let mut seen = self.seen.borrow_mut();
        while let Some(Ok(report)) = it.next() {
            match seen.iter_mut().find(|b| b.0.raw() == report.addr.raw()) {
                None => {
                    print!("discovered: ");
                    let mut first_part = true;
                    for x in report.addr.raw() {
                        if first_part {
                            first_part = false;
                        } else {
                            print!(":");
                        }
                        print!("{x:02X}");
                    }
                    // if let Ok(x) = String::from_utf16be(report.data) {
                    //     print!(" {x}");
                    // } else {
                    //     print!(" {}", String::from_utf8_lossy(report.data));
                    // }
                    let device_name = extract_name_from_ad_data(report.data);
                    if let Some(ref x) = device_name {
                        print!(" [{x}]");
                    }
                    // print!("\n#data(len={})", report.data.len());
                    // for x in report.data {
                    //     print!(" {x:02X}");
                    // }
                    println!();
                    if seen.is_full() {
                        seen.pop_front();
                    }
                    seen.push_back((report.addr, device_name)).unwrap();

                }
                Some((_, name)) if name.is_none() => {
                    let device_name = extract_name_from_ad_data(report.data);
                    if let Some(x) = device_name {
                        let mut first_part = true;
                        for x in report.addr.raw() {
                            if first_part {
                                first_part = false;
                            } else {
                                print!(":");
                            }
                            print!("{x:02X}");
                        }
                        println!(" [{x}]");
                        *name = Some(x);
                    }

                }
                _ => {}
            }
        }
    }
}
