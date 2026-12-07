//! A 3D view of the simulated car in the browser: `ecusim web` serves a
//! three.js page, the simulator's status as JSON, control requests, and 3D
//! models (GLB, made from OpenGK scans with `tools/obj2glb.py`) from a folder
//! outside the repository. Std only: plain HTTP/1.1, one thread per request,
//! the page polls `/status`.
//!
//! Routes:
//! - `GET /` the viewer page
//! - `GET /status` the latest `STATUS` line as a JSON object of strings
//! - `POST /set` body `NAME VALUE` lines: `SET` each on the simulator
//! - `GET /models` the `.glb` files in the models folder, JSON list
//! - `GET /models/FILE.glb` one model; `GET /models/scene.json` an optional
//!   layout (hotspots), `PUT /models/scene.json` saves it
//!
//! Binds to 127.0.0.1 by default: it can switch the simulated ignition and
//! inject faults, so it is for this machine only.

use std::collections::BTreeMap;
use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use crate::client::Conn;
use crate::proto::{ToClient, ToServer};

const PAGE: &str = include_str!("../web/viewer.html");

type Status = Arc<Mutex<BTreeMap<String, String>>>;

/// Keep the latest status from the simulator, reconnecting as needed.
fn watch(socket: PathBuf, status: Status) {
    loop {
        if let Ok(mut c) = Conn::connect(&socket)
            && c.send(&ToServer::Watch).is_ok()
        {
            while let Ok(m) = c.recv_timeout(Duration::from_secs(2)) {
                match m {
                    Some(ToClient::Status(kv)) => {
                        if let Ok(mut s) = status.lock() {
                            *s = kv.into_iter().collect();
                        }
                    }
                    Some(_) => {}
                    None => break,
                }
            }
        }
        if let Ok(mut s) = status.lock() {
            s.clear();
        }
        std::thread::sleep(Duration::from_secs(1));
    }
}

fn json_str(s: &str) -> String {
    let mut out = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

fn respond(w: &mut TcpStream, code: &str, ctype: &str, body: &[u8]) -> io::Result<()> {
    write!(
        w,
        "HTTP/1.1 {code}\r\nContent-Type: {ctype}\r\nContent-Length: {}\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",
        body.len()
    )?;
    w.write_all(body)
}

/// A file name in the models folder: plain names only, no paths.
fn model_path(dir: &Path, name: &str) -> Option<PathBuf> {
    let ok = !name.is_empty()
        && name
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '.'))
        && !name.starts_with('.');
    ok.then(|| dir.join(name))
}

fn set(socket: &Path, body: &str) -> Result<(), String> {
    let mut c = Conn::connect(socket).map_err(|e| e.to_string())?;
    for line in body.lines() {
        let mut p = line.split_whitespace();
        if let (Some(name), Some(value)) = (p.next(), p.next()) {
            c.send(&ToServer::Set {
                name: name.into(),
                value: value.into(),
            })
            .map_err(|e| e.to_string())?;
        }
    }
    match c.recv_timeout(Duration::from_millis(80)) {
        Ok(Some(ToClient::Err(e))) => Err(e),
        _ => Ok(()),
    }
}

fn handle(mut s: TcpStream, socket: &Path, models: &Path, status: &Status) -> io::Result<()> {
    s.set_read_timeout(Some(Duration::from_secs(10)))?;
    let mut r = BufReader::new(s.try_clone()?);
    let mut first = String::new();
    r.read_line(&mut first)?;
    let mut parts = first.split_whitespace();
    let (method, path) = (parts.next().unwrap_or(""), parts.next().unwrap_or("/"));
    let path = path.split('?').next().unwrap_or("/").to_string();
    let mut len = 0usize;
    loop {
        let mut h = String::new();
        if r.read_line(&mut h)? == 0 || h.trim().is_empty() {
            break;
        }
        if let Some((k, v)) = h.split_once(':')
            && k.eq_ignore_ascii_case("content-length")
        {
            len = v.trim().parse().unwrap_or(0);
        }
    }
    let mut body = vec![0; len.min(4 << 20)];
    r.read_exact(&mut body)?;
    let body = String::from_utf8_lossy(&body).to_string();
    match (method, path.as_str()) {
        ("GET", "/") => respond(
            &mut s,
            "200 OK",
            "text/html; charset=utf-8",
            PAGE.as_bytes(),
        ),
        ("GET", "/favicon.ico") => respond(&mut s, "204 No Content", "text/plain", b""),
        ("GET", "/status") => {
            let st = status.lock().map(|m| m.clone()).unwrap_or_default();
            let j: Vec<String> = st
                .iter()
                .map(|(k, v)| format!("{}:{}", json_str(k), json_str(v)))
                .collect();
            respond(
                &mut s,
                "200 OK",
                "application/json",
                format!("{{{}}}", j.join(",")).as_bytes(),
            )
        }
        ("POST", "/set") => match set(socket, &body) {
            Ok(()) => respond(&mut s, "204 No Content", "text/plain", b""),
            Err(e) => respond(&mut s, "400 Bad Request", "text/plain", e.as_bytes()),
        },
        ("GET", "/models") => {
            let mut names: Vec<String> = std::fs::read_dir(models)
                .map(|d| {
                    d.filter_map(|e| e.ok())
                        .map(|e| e.file_name().to_string_lossy().to_string())
                        .filter(|n| n.ends_with(".glb"))
                        .collect()
                })
                .unwrap_or_default();
            names.sort();
            let j: Vec<String> = names.iter().map(|n| json_str(n)).collect();
            respond(
                &mut s,
                "200 OK",
                "application/json",
                format!("[{}]", j.join(",")).as_bytes(),
            )
        }
        ("PUT", "/models/scene.json") => {
            std::fs::write(models.join("scene.json"), body.as_bytes())?;
            respond(&mut s, "204 No Content", "text/plain", b"")
        }
        ("GET", p) if p.starts_with("/models/") => match model_path(models, &p[8..]) {
            Some(f) if f.is_file() => {
                let ctype = if p.ends_with(".json") {
                    "application/json"
                } else {
                    "model/gltf-binary"
                };
                respond(&mut s, "200 OK", ctype, &std::fs::read(f)?)
            }
            _ => respond(&mut s, "404 Not Found", "text/plain", b"not found"),
        },
        _ => respond(&mut s, "404 Not Found", "text/plain", b"not found"),
    }
}

/// Serve the 3D view on `listen` for the simulator on `socket`, forever.
pub fn serve(socket: &Path, listen: &str, models: &Path) -> io::Result<()> {
    let listener = TcpListener::bind(listen)?;
    let status: Status = Arc::default();
    {
        let (socket, status) = (socket.to_path_buf(), status.clone());
        std::thread::spawn(move || watch(socket, status));
    }
    eprintln!(
        "ecusim: 3D view on http://{listen}/ (models from {})",
        models.display()
    );
    for s in listener.incoming() {
        let Ok(s) = s else { continue };
        let (socket, models, status) = (socket.to_path_buf(), models.to_path_buf(), status.clone());
        std::thread::spawn(move || {
            let _ = handle(s, &socket, &models, &status);
        });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn model_names_stay_in_the_folder() {
        let d = Path::new("/m");
        assert_eq!(
            model_path(d, "hood.glb"),
            Some(PathBuf::from("/m/hood.glb"))
        );
        assert_eq!(model_path(d, "../secret"), None);
        assert_eq!(model_path(d, "a/b.glb"), None);
        assert_eq!(model_path(d, ".hidden"), None);
        assert_eq!(model_path(d, ""), None);
    }

    #[test]
    fn json_strings_are_escaped() {
        assert_eq!(json_str("a\"b\\c\n"), "\"a\\\"b\\\\c\\u000a\"");
    }
}
