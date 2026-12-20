//! Shows how the base stations hear a phone, as it happens, on a web page.
//!
//! Subscribes to the metrics of each OCUDU gNB over its remote control (a
//! WebSocket) and passes every report on to the browsers that look at the
//! page, as server-sent events. The page can also ask a gNB to hand a phone
//! over to the other cell.

use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::process::ExitCode;
use std::sync::mpsc::{channel, Sender};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

const USAGE: &str = "usage: nrwatch LISTEN:PORT GNB_1:PORT GNB_2:PORT
  serves a page at LISTEN that shows what the gNBs of cell 1 and cell 2 report
  about their phones, from their remote control ports";

const PAGE: &str = include_str!("nrwatch.html");

/// Browsers that are listening.
type Listeners = Arc<Mutex<Vec<Sender<String>>>>;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [listen, first, second] = &args[..] else {
        eprintln!("{USAGE}");
        return ExitCode::from(2);
    };
    let listener = match TcpListener::bind(listen) {
        Ok(listener) => listener,
        Err(e) => {
            eprintln!("nrwatch: cannot listen at {listen}: {e}");
            return ExitCode::FAILURE;
        }
    };
    let listeners = Listeners::default();
    let stations = [first.clone(), second.clone()];
    for (i, station) in stations.iter().enumerate() {
        let (station, listeners) = (station.clone(), Arc::clone(&listeners));
        thread::spawn(move || follow(i + 1, &station, &listeners));
    }
    println!("nrwatch: page at http://{listen}/");
    for stream in listener.incoming().flatten() {
        let (stations, listeners) = (stations.clone(), Arc::clone(&listeners));
        thread::spawn(move || _ = serve(stream, &stations, &listeners));
    }
    ExitCode::SUCCESS
}

/// Tells all browsers; forgets those that have gone.
fn tell(listeners: &Listeners, event: &str) {
    let mut all = listeners.lock().expect("no panics while locked");
    all.retain(|one| one.send(event.to_string()).is_ok());
}

/// Passes on what the gNB of `cell` reports, for as long as it is there, and
/// looks for it again when it is not.
fn follow(cell: usize, station: &str, listeners: &Listeners) {
    loop {
        let state = |up: bool| format!(r#"{{"cell":{cell},"up":{up}}}"#);
        if let Ok(mut socket) = open(station) {
            if send_text(&mut socket, r#"{"cmd":"metrics_subscribe"}"#).is_ok() {
                tell(listeners, &state(true));
                while let Ok(report) = receive_text(&mut socket) {
                    // One line for each event.
                    let report: String = report.chars().filter(|c| *c != '\n' && *c != '\r').collect();
                    tell(listeners, &format!(r#"{{"cell":{cell},"report":{report}}}"#));
                }
            }
        }
        tell(listeners, &state(false));
        thread::sleep(Duration::from_secs(2));
    }
}

/// Opens a WebSocket to a gNB's remote control.
fn open(station: &str) -> io::Result<TcpStream> {
    let mut socket = TcpStream::connect(station)?;
    socket.set_nodelay(true)?;
    // Reports come at least once a second, or the gNB is gone.
    socket.set_read_timeout(Some(Duration::from_secs(10)))?;
    write!(
        socket,
        "GET / HTTP/1.1\r\nHost: {station}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n\
         Sec-WebSocket-Key: bnJ3YXRjaCBsaXN0ZW5zIGlu\r\nSec-WebSocket-Version: 13\r\n\r\n"
    )?;
    // The answer to the greeting ends with an empty line.
    let mut seen = Vec::new();
    while !seen.ends_with(b"\r\n\r\n") {
        let mut byte = [0];
        socket.read_exact(&mut byte)?;
        seen.push(byte[0]);
    }
    if !seen.starts_with(b"HTTP/1.1 101") {
        return Err(io::Error::other("no WebSocket there"));
    }
    Ok(socket)
}

const TEXT: u8 = 1;
const CLOSE: u8 = 8;
const PING: u8 = 9;
const PONG: u8 = 10;

/// Sends one frame, masked with zeros, which leaves it as it is.
fn send(socket: &mut TcpStream, kind: u8, body: &[u8]) -> io::Result<()> {
    let mut frame = vec![0x80 | kind];
    match body.len() {
        n @ 0..126 => frame.push(0x80 | n as u8),
        n => {
            frame.push(0x80 | 126);
            frame.extend((n as u16).to_be_bytes());
        }
    }
    frame.extend([0; 4]);
    frame.extend(body);
    socket.write_all(&frame)
}

fn send_text(socket: &mut TcpStream, text: &str) -> io::Result<()> {
    send(socket, TEXT, text.as_bytes())
}

/// The next message of text, with the pings in between answered.
fn receive_text(socket: &mut TcpStream) -> io::Result<String> {
    let mut message = Vec::new();
    loop {
        let mut head = [0; 2];
        socket.read_exact(&mut head)?;
        let length = match head[1] & 0x7f {
            126 => {
                let mut long = [0; 2];
                socket.read_exact(&mut long)?;
                u16::from_be_bytes(long) as usize
            }
            127 => {
                let mut long = [0; 8];
                socket.read_exact(&mut long)?;
                u64::from_be_bytes(long) as usize
            }
            n => n as usize,
        };
        if length > 1 << 22 {
            return Err(io::Error::other("too long a frame"));
        }
        let mut body = vec![0; length];
        socket.read_exact(&mut body)?;
        match head[0] & 15 {
            PING => send(socket, PONG, &body)?,
            PONG => {}
            CLOSE => return Err(io::Error::other("closed")),
            // Text, or more of it.
            _ => {
                message.extend(body);
                if head[0] & 0x80 != 0 {
                    return Ok(String::from_utf8_lossy(&message).into_owned());
                }
            }
        }
    }
}

/// Sends one command to a gNB and returns its answer.
fn ask(station: &str, command: &str) -> io::Result<String> {
    let mut socket = open(station)?;
    socket.set_read_timeout(Some(Duration::from_secs(2)))?;
    send_text(&mut socket, command)?;
    receive_text(&mut socket)
}

/// Answers one browser.
fn serve(mut stream: TcpStream, stations: &[String; 2], listeners: &Listeners) -> io::Result<()> {
    let mut first = String::new();
    let mut reader = BufReader::new(stream.try_clone()?);
    reader.read_line(&mut first)?;
    // The rest of the request does not matter.
    let mut line = String::new();
    while reader.read_line(&mut line)? > 2 {
        line.clear();
    }
    let path = first.split_whitespace().nth(1).unwrap_or("/");
    let (path, query) = path.split_once('?').unwrap_or((path, ""));
    let number = |name: &str| -> Option<u32> {
        query.split('&').find_map(|pair| pair.strip_prefix(name)?.strip_prefix('=')?.parse().ok())
    };
    match path {
        "/" => answer(&mut stream, "text/html; charset=utf-8", PAGE),
        "/events" => {
            let (sender, events) = channel();
            listeners.lock().expect("no panics while locked").push(sender);
            stream.write_all(b"HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nCache-Control: no-store\r\nConnection: keep-alive\r\n\r\n")?;
            loop {
                // A line now and then tells whether the browser is still there.
                match events.recv_timeout(Duration::from_secs(5)) {
                    Ok(event) => write!(stream, "data: {event}\n\n")?,
                    Err(_) => stream.write_all(b": still here\n\n")?,
                }
                stream.flush()?;
            }
        }
        "/handover" => {
            let (Some(from), Some(rnti)) = (number("from").filter(|c| (1..=2).contains(c)), number("rnti")) else {
                return answer(&mut stream, "text/plain", "from=1|2 and rnti=NUMBER are needed");
            };
            let to = 3 - from;
            let command = format!(
                r#"{{"cmd":"trigger_handover","serving_pci":{from},"rnti":{rnti},"target_pci":{to},"plmn":"99970","tac":1}}"#
            );
            let said = ask(&stations[from as usize - 1], &command).unwrap_or_else(|e| format!("no answer: {e}"));
            tell(listeners, &format!(r#"{{"cell":{from},"handover":{to},"rnti":{rnti}}}"#));
            answer(&mut stream, "text/plain", &said)
        }
        _ => stream.write_all(b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n"),
    }
}

fn answer(stream: &mut TcpStream, kind: &str, body: &str) -> io::Result<()> {
    write!(
        stream,
        "HTTP/1.1 200 OK\r\nContent-Type: {kind}\r\nContent-Length: {}\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n{body}",
        body.len()
    )
}
