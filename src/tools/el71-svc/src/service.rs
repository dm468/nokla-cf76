/// El71 remote service: runs /data/local/el71n/el71.sh {start|flash|stop|status} as root through su.
/// Gated by the `sideload` permission (create + every method).  Responders are `&Responder`
/// (api-daemon of KaiOS 3.1), the calls run inline on the child IPC thread; start/stop only
/// spawn a detached root shell and return at once.
use crate::generated::common::*;
use crate::generated::service::*;
use common::core::BaseMessage;
use common::traits::{
    CommonResponder, OriginAttributes, Service, SessionSupport, Shared, SharedSessionContext,
    StateLogger, TrackerId,
};
use log::{error, info};
use std::process::{Command, Stdio};

pub const PERMISSION: &str = "sideload";
const SU: &str = "/system/xbin/su";
const EL71SH: &str = "/data/local/el71n/el71.sh";
const LOG: &str = "/data/local/el71n/out/el71/svc.log";

/// Run a shell command as root (su -c) and return its stdout.
fn su(cmd: &str) -> Result<String, String> {
    let out = Command::new(SU)
        .arg("-c")
        .arg(cmd)
        .stdin(Stdio::null())
        .output()
        .map_err(|e| format!("cannot run {}: {}", SU, e))?;
    Ok(String::from_utf8_lossy(&out.stdout).trim().to_string())
}

fn running() -> bool {
    su("pgrep -x el71run >/dev/null && echo yes").map(|s| s == "yes").unwrap_or(false)
}

/// el71.sh ACTION in its own session, detached from this daemon (survives b2g being stopped).
fn detached(action: &str) -> Result<(), String> {
    let cmd = format!(
        "[ -f {sh} ] || {{ echo missing; exit 0; }}; mkdir -p /data/local/el71n/out/el71; \
         echo \"$(date '+%F %T') svc {a}\" >> {log}; \
         setsid nohup sh {sh} {a} </dev/null >>{log} 2>&1 & echo ok",
        sh = EL71SH, a = action, log = LOG
    );
    match su(&cmd)?.as_str() {
        "ok" => Ok(()),
        "missing" => Err(format!("{} missing (tools/el71-phone.sh install)", EL71SH)),
        other => Err(format!("su failed: '{}'", other)),
    }
}

pub struct State;
impl StateLogger for State {}

pub struct El71Impl {
    id: TrackerId,
    origin_attributes: OriginAttributes,
}

impl El71 for El71Impl {}

impl El71FactoryMethods for El71Impl {
    fn start(&mut self, responder: &El71FactoryStartResponder) {
        if responder.maybe_send_permission_error(&self.origin_attributes, PERMISSION, "start EL71") {
            return;
        }
        if running() {
            return responder.resolve("running".into());
        }
        info!("el71 start for {}", self.origin_attributes.identity());
        match detached("start") {
            Ok(()) => responder.resolve("starting".into()),
            Err(e) => responder.reject(e),
        }
    }

    fn start_flash(&mut self, responder: &El71FactoryStartFlashResponder) {
        if responder.maybe_send_permission_error(&self.origin_attributes, PERMISSION, "start EL71 flash mode") {
            return;
        }
        if running() {
            return responder.resolve("running".into());
        }
        info!("el71 flash mode for {}", self.origin_attributes.identity());
        match detached("flash") {
            Ok(()) => responder.resolve("starting".into()),
            Err(e) => responder.reject(e),
        }
    }

    fn stop(&mut self, responder: &El71FactoryStopResponder) {
        if responder.maybe_send_permission_error(&self.origin_attributes, PERMISSION, "stop EL71") {
            return;
        }
        match detached("stop") {
            Ok(()) => responder.resolve("stopping".into()),
            Err(e) => responder.reject(e),
        }
    }

    fn status(&mut self, responder: &El71FactoryStatusResponder) {
        if responder.maybe_send_permission_error(&self.origin_attributes, PERMISSION, "EL71 status") {
            return;
        }
        match su(&format!("sh {} status 2>&1 | head -1", EL71SH)) {
            Ok(s) => responder.resolve(s),
            Err(e) => responder.reject(e),
        }
    }

    fn card(&mut self, responder: &El71FactoryCardResponder, args: String) {
        if responder.maybe_send_permission_error(&self.origin_attributes, PERMISSION, "EL71 memory card") {
            return;
        }
        let ok = !args.is_empty()
            && args.len() < 512
            && args.chars().all(|c| c.is_ascii_alphanumeric() || " ._-+/".contains(c));
        if !ok {
            return responder.reject("bad characters in card arguments".into());
        }
        match su(&format!("sh {} card {} 2>&1", EL71SH, args)) {
            Ok(s) => responder.resolve(s),
            Err(e) => responder.reject(e),
        }
    }
}

impl Service<El71Impl> for El71Impl {
    type State = State;

    fn shared_state() -> Shared<Self::State> {
        Shared::adopt(State)
    }

    fn create(
        origin_attributes: &OriginAttributes,
        _context: SharedSessionContext,
        _state: Shared<Self::State>,
        helper: SessionSupport,
    ) -> Result<El71Impl, String> {
        info!("el71::create for {}", origin_attributes.identity());
        Ok(El71Impl {
            id: helper.session_tracker_id().service(),
            origin_attributes: origin_attributes.clone(),
        })
    }

    fn format_request(&mut self, _transport: &SessionSupport, message: &BaseMessage) -> String {
        let req: Result<El71FromClient, common::BincodeError> =
            common::deserialize_bincode(&message.content);
        match req {
            Ok(req) => format!("el71 request: {:?}", req),
            Err(err) => format!("Unable to format el71 request: {:?}", err),
        }
    }

    fn on_request(&mut self, transport: &SessionSupport, message: &BaseMessage) {
        self.dispatch_request(transport, message);
    }

    fn release_object(&mut self, object_id: u32) -> bool {
        error!("Releasing object {} in el71 service", object_id);
        false
    }
}

impl Drop for El71Impl {
    fn drop(&mut self) {
        info!("Dropping el71 Service #{}", self.id);
    }
}
