// WebSocket client: reconnect with backoff, per-connection sequence numbers,
// measured RTT (ping/pong) and command->state latency. Commands are never queued
// while disconnected, so nothing stale is replayed after a reconnect.
import { PROTOCOL_VERSION, type ClientCommand, type ServerMsg } from './protocol'

export type ConnStatus = 'connecting' | 'open' | 'closed'

export interface ConnectionEvents {
  onStatus(s: ConnStatus): void
  onMessage(m: ServerMsg): void
  onRtt(ms: number): void
  onCommandLatency(ms: number): void
  onDropped(cmd: ClientCommand['type']): void
}

const PING_HZ = 5

export class Connection {
  private ws: WebSocket | null = null
  private seq = 0
  private backoffMs = 250
  private pingTimer: number | undefined
  private pendingCmds = new Map<number, number>() // seq -> send time [ms]
  private disposed = false
  private readonly url: string
  private readonly ev: ConnectionEvents

  constructor(url: string, ev: ConnectionEvents) {
    this.url = url
    this.ev = ev
    this.open()
  }

  private open(): void {
    if (this.disposed) return
    this.ev.onStatus('connecting')
    const ws = new WebSocket(this.url)
    this.ws = ws
    ws.onopen = () => {
      this.seq = 0
      this.pendingCmds.clear()
      this.backoffMs = 250
      this.ev.onStatus('open')
      this.send({ type: 'hello', protocol: PROTOCOL_VERSION })
      this.pingTimer = window.setInterval(() => this.send({ type: 'ping', client_time: performance.now() }), 1000 / PING_HZ)
    }
    ws.onmessage = (e: MessageEvent<string>) => {
      let msg: ServerMsg
      try {
        msg = JSON.parse(e.data) as ServerMsg
      } catch {
        return
      }
      if (msg.type === 'pong') this.ev.onRtt(performance.now() - msg.client_time)
      if (msg.type === 'state') this.resolveLatency(msg.last_cmd_seq)
      this.ev.onMessage(msg)
    }
    ws.onclose = () => {
      window.clearInterval(this.pingTimer)
      this.ws = null
      this.ev.onStatus('closed')
      if (!this.disposed) {
        window.setTimeout(() => this.open(), this.backoffMs)
        this.backoffMs = Math.min(this.backoffMs * 2, 5000)
      }
    }
  }

  private resolveLatency(lastSeq: number): void {
    let latest: number | null = null
    for (const [s, t] of this.pendingCmds) {
      if (s <= lastSeq) {
        latest = t
        this.pendingCmds.delete(s)
      }
    }
    if (latest !== null) this.ev.onCommandLatency(performance.now() - latest)
    if (this.pendingCmds.size > 256) this.pendingCmds.clear()
  }

  /** Returns the seq used, or null if the command was dropped (not connected). */
  send(cmd: ClientCommand): number | null {
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) {
      if (cmd.type !== 'ping' && cmd.type !== 'hello') this.ev.onDropped(cmd.type)
      return null
    }
    const seq = this.seq++
    if (cmd.type === 'joint_targets' || cmd.type === 'cartesian_target' || cmd.type === 'gripper') {
      this.pendingCmds.set(seq, performance.now())
    }
    this.ws.send(JSON.stringify({ ...cmd, seq }))
    return seq
  }

  dispose(): void {
    this.disposed = true
    window.clearInterval(this.pingTimer)
    this.ws?.close()
  }
}
