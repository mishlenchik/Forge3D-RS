use forge_agent::autopilot;
use forge_core::{ForgeError, Result};
use std::io::{self, Write};

pub fn eval(args: &[String]) -> Result<()> {
    let mut seed = None;
    let mut output = None;
    for pair in args.chunks(2) {
        match pair {
            [flag, path] if flag == "--trace" && output.is_none() => output = Some(path),
            [flag, n] if flag == "--seed" && seed.is_none() => {
                seed = Some(
                    n.parse::<u64>()
                        .map_err(|_| ForgeError("seed must be u64".into()))?,
                )
            }
            _ => {
                return Err(ForgeError(
                    "usage: eval autopilot [--seed <u64>] [--trace <new.jsonl>]".into(),
                ))
            }
        }
    }
    let trace: Box<dyn Write> = if let Some(path) = output {
        Box::new(
            std::fs::OpenOptions::new()
                .create_new(true)
                .write(true)
                .open(path)?,
        )
    } else {
        Box::new(io::sink())
    };
    let report = autopilot::evaluate(seed.unwrap_or(autopilot::DEFAULT_SEED), trace)?;
    println!(
        "{}",
        serde_json::to_string_pretty(&report).map_err(|e| ForgeError(e.to_string()))?
    );
    if !report.passed() {
        return Err(ForgeError(format!(
            "autopilot recovered {}/{}",
            report.recovered_count(),
            report.trials.len()
        )));
    }
    Ok(())
}
