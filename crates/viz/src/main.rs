//! Shows the data the robot reports in Rerun. Read-only: nothing is ever sent to the robot.

mod blueprint;
mod model;
mod telemetry;

use std::io::{ErrorKind, Read};
use std::path::PathBuf;
use std::time::Duration;

use anyhow::{Context as _, bail};
use clap::Parser;
use r550_core::protocol::ReportDecoder;
use rerun::{TextLog, TextLogLevel};
use serialport::ClearBuffer;

use crate::telemetry::Telemetry;

const BAUD_RATE: u32 = 115_200;
const SILENCE_TIMEOUT: Duration = Duration::from_secs(1);

#[derive(Parser)]
struct Args {
    /// Serial device of the robot, or `-` to read standard input.
    input: String,
    /// The robot model.
    #[arg(long, default_value = concat!(env!("CARGO_MANIFEST_DIR"), "/../../urdf/r550.urdf"))]
    urdf: PathBuf,
    #[command(flatten)]
    rerun: rerun::clap::RerunArgs,
}

fn main() -> anyhow::Result<()> {
    let args = Args::parse();
    let stdin = args.input == "-";
    // Open the input first, so that a wrong device does not leave an empty viewer behind.
    let mut input: Box<dyn Read> = if stdin {
        Box::new(std::io::stdin().lock())
    } else {
        let port = serialport::new(&args.input, BAUD_RATE)
            .timeout(SILENCE_TIMEOUT)
            .open()
            .with_context(|| format!("cannot open {}", args.input))?;
        // Frames left over from the last reader would look like a gap of lost frames.
        port.clear(ClearBuffer::Input)?;
        Box::new(port)
    };
    let (rec, _guard) = args
        .rerun
        .init_with_blueprint("r550", blueprint::blueprint())?;
    let mut telemetry = Telemetry::new(rec.clone(), &args.urdf)?;

    let mut decoder = ReportDecoder::new();
    let mut buffer = [0; 1024];
    let mut silent = false;
    loop {
        match input.read(&mut buffer) {
            Ok(0) if stdin => break,
            Ok(0) => bail!("{} was closed", args.input),
            Ok(len) => {
                silent = false;
                for &byte in &buffer[..len] {
                    if let Some(report) = decoder.push(byte) {
                        telemetry.log(&report)?;
                    }
                }
            }
            Err(error) if error.kind() == ErrorKind::TimedOut => {
                if !silent {
                    silent = true;
                    let message = format!("no data from {}", args.input);
                    rec.log("log", &TextLog::new(message).with_level(TextLogLevel::WARN))?;
                }
            }
            Err(error) if error.kind() == ErrorKind::Interrupted => {}
            Err(error) => return Err(error).with_context(|| format!("reading {}", args.input)),
        }
    }
    rec.flush_blocking()?;
    Ok(())
}
