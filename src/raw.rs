//! A port without a policy engine, for tests of real devices: Rp and VCONN
//! by hand, MessageIDs by hand, GoodCRC and detach handling switchable. It is
//! the same `Port`, so timing and receive are those of the real one. It
//! never gets a `PowerHandle`: VBUS is not raw's business. Feature `raw`
//! with a role: `new_source` needs `source`, `new_sink` needs `sink`.

use core::marker::PhantomData;
use core::sync::atomic::Ordering;

use embassy_sync::blocking_mutex::raw::RawMutex;

use crate::codec::frame::Sop;
use crate::message::Message;
#[cfg(feature = "source")]
use crate::phy::Rp;
use crate::phy::{CcPhy, CcSense, CcTermination, Vconn};
use crate::port::{
    InjectReport, Injection, MessageId, Port, PortConfigError, PortEvent, PortLink, RawHandle,
    SendError, TxRequest,
};
#[cfg(feature = "sink")]
use crate::port::{SinkPortConfig, SinkRole};
#[cfg(feature = "source")]
use crate::port::{SourcePortConfig, SourceRole};

/// A `Port` without a policy engine; downstream drives it through the
/// `RawPortHandle` and runs it with `run`.
pub struct RawPort<'a, M: RawMutex, P: CcPhy, S: CcSense, T: CcTermination, V: Vconn> {
    port: Port<'a, M, P, S, T, V>,
}

impl<'a, M, P, S, T, V> RawPort<'a, M, P, S, T, V>
where
    M: RawMutex,
    P: CcPhy,
    S: CcSense,
    T: CcTermination,
    V: Vconn,
{
    /// Builds a raw source port and its handle: Rp, VCONN, attach on the sink's
    /// Rd.
    ///
    /// # Errors
    ///
    /// Returns `Err` with the error of `SourcePortConfig::validate` if `config`
    /// fails it.
    #[cfg(feature = "source")]
    pub fn new_source(
        link: &'a PortLink<M>,
        phy: P,
        sense: S,
        termination: T,
        vconn: V,
        config: SourcePortConfig,
    ) -> Result<(Self, RawPortHandle<'a, M, SourceRole>), PortConfigError> {
        let (port, _) = Port::new_source(link, phy, sense, termination, vconn, config)?;
        let port = RawPort {
            port: port.into_raw_port(),
        };
        Ok((port, RawPortHandle::new(link)))
    }

    /// Builds a raw sink port and its handle: Rd, attach on the source's Rp and
    /// VBUS.
    ///
    /// # Errors
    ///
    /// Returns `Err` with the error of `SinkPortConfig::validate` if `config`
    /// fails it.
    #[cfg(feature = "sink")]
    pub fn new_sink(
        link: &'a PortLink<M>,
        phy: P,
        sense: S,
        termination: T,
        vconn: V,
        config: SinkPortConfig,
    ) -> Result<(Self, RawPortHandle<'a, M, SinkRole>), PortConfigError> {
        let (port, _) = Port::new_sink(link, phy, sense, termination, vconn, config)?;
        let port = RawPort {
            port: port.into_raw_port(),
        };
        Ok((port, RawPortHandle::new(link)))
    }

    /// The port task: runs forever, attach after attach.
    pub async fn run(&mut self) -> ! {
        self.port.run().await
    }
}

/// Downstream's side of a `RawPort`, with its role as `PortHandle` has it.
/// Attach and detach still come as events; after a detach a source port
/// turns VCONN off and Rp back to 3 A, as always.
pub struct RawPortHandle<'a, M: RawMutex, R> {
    link: &'a PortLink<M>,
    role: PhantomData<R>,
}

#[cfg(feature = "source")]
impl<'a, M: RawMutex> RawPortHandle<'a, M, SourceRole> {
    /// Sets the Rp a source port shows while attached; it also sets the
    /// thresholds the detach check reads the lines with.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `SendError::NotAttached` if no partner is attached,
    /// or `HardReset` if a Hard Reset came while the request waited.
    pub async fn set_rp(&mut self, rp: Rp) -> Result<(), SendError> {
        self.link.request(TxRequest::Rp(rp)).await
    }

    /// Switches VCONN on or off on the line opposite the sink.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `SendError::NotAttached` if no partner is attached,
    /// or `HardReset` if a Hard Reset came while the request waited.
    pub async fn set_vconn(&mut self, on: bool) -> Result<(), SendError> {
        self.link.request(TxRequest::Vconn(on)).await
    }
}

impl<'a, M: RawMutex, R> RawPortHandle<'a, M, R> {
    /// Makes the handle for the port of `link`.
    fn new(link: &'a PortLink<M>) -> Self {
        RawPortHandle {
            link,
            role: PhantomData,
        }
    }

    /// The raw hooks of the port: injections, the GoodCRC plan and the tap.
    pub fn raw(&self) -> RawHandle<'a, M> {
        self.link.raw()
    }

    /// Whether a partner is attached: from the Attached event to the Detached
    /// one.
    pub fn is_attached(&self) -> bool {
        self.link.attached.load(Ordering::Relaxed)
    }

    /// The next event from the port, waiting for one. Messages come as
    /// received, retries too.
    pub async fn next_event(&mut self) -> PortEvent {
        self.link.events.receive().await
    }

    /// The next event if one is queued.
    pub fn try_next_event(&mut self) -> Option<PortEvent> {
        self.link.events.try_receive().ok()
    }

    /// Sends a message once, with the MessageID given or the port's next one:
    /// `Injection::Message` through `RawHandle::inject`.
    ///
    /// # Errors
    ///
    /// As for `RawHandle::inject`.
    pub async fn send(
        &mut self,
        sop: Sop,
        message: Message,
        id: MessageId,
        wait_good_crc: bool,
    ) -> Result<InjectReport, SendError> {
        self.raw()
            .inject(Injection::Message { sop, message, id }, wait_good_crc)
            .await
    }

    /// Sends Hard Reset Signaling. The port's MessageIDs start over, so
    /// `MessageId::Auto` stays right (an injected Hard Reset frame does not
    /// reset them).
    ///
    /// # Errors
    ///
    /// As for `PortHandle::hard_reset`.
    pub async fn hard_reset(&mut self) -> Result<(), SendError> {
        self.link.request(TxRequest::HardReset).await
    }

    /// Sets the MessageIDs of SOP back to 0, as before a Soft_Reset.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `SendError::NotAttached` if no partner is attached,
    /// or `HardReset` if a Hard Reset came while the request waited.
    pub async fn reset_protocol(&mut self) -> Result<(), SendError> {
        self.link.request(TxRequest::ResetProtocol(Sop::Sop)).await
    }

    /// Runs Type-C Error Recovery: Rp and VCONN off for tErrorRecovery (USB
    /// Type-C), then a detach and a new attach.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `SendError::NotAttached` if no partner is attached,
    /// or `HardReset` if a Hard Reset came while the request waited.
    pub async fn error_recovery(&mut self) -> Result<(), SendError> {
        self.link.request(TxRequest::ErrorRecovery).await
    }

    /// Switches the automatic GoodCRC on or off. Off: received messages get no
    /// GoodCRC (send one by hand, or not).
    pub fn set_auto_good_crc(&mut self, on: bool) {
        self.link.raw.auto_good_crc.store(on, Ordering::Relaxed);
    }

    /// Switches the automatic detach on or off. Off: the port stays in the
    /// session whatever the lines read, for tests that short or open CC on
    /// purpose.
    pub fn set_auto_detach(&mut self, on: bool) {
        self.link.raw.auto_detach.store(on, Ordering::Relaxed);
    }
}
