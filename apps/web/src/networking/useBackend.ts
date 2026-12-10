// Wires the Connection to the store and handles target (re)initialisation.
import { useEffect } from 'react'
import { Connection } from './connection'
import { useTeleop } from '../stores/teleop'
import { snapTargetToEe } from '../controls/targetActions'
import type { RobotSummary } from './protocol'

export function useBackend(): void {
  useEffect(() => {
    const store = useTeleop.getState()
    let needTargetInit = true
    fetch('/api/robots')
      .then((r) => r.json() as Promise<RobotSummary[]>)
      .then((robots) => store.set({ robots }))
      .catch((e: unknown) => store.pushLog('error', `robot list: ${String(e)}`))

    const proto = location.protocol === 'https:' ? 'wss' : 'ws'
    const conn = new Connection(`${proto}://${location.host}/ws`, {
      onStatus: (s) => {
        store.set({ status: s })
        store.pushLog(s === 'closed' ? 'warn' : 'info', `connection ${s}`)
        if (s === 'open') needTargetInit = true
      },
      onRtt: (ms) => useTeleop.getState().addRtt(ms),
      onCommandLatency: (ms) => useTeleop.getState().addCmdLatency(ms),
      onDropped: (t) => useTeleop.getState().pushLog('warn', `dropped ${t}: not connected`),
      onMessage: (m) => {
        const s = useTeleop.getState()
        switch (m.type) {
          case 'welcome':
          case 'robot_loaded':
            s.set({ caps: m.capabilities, state: null, target: null })
            needTargetInit = true
            s.pushLog('info', `${m.type === 'welcome' ? 'session' : 'loaded'}: ${m.capabilities.display_name} / ${m.capabilities.scene}`)
            break
          case 'reset_done':
            needTargetInit = true
            s.pushLog('info', 'simulation reset')
            break
          case 'state':
            if (s.caps && m.robot_id !== s.caps.robot_id) return
            s.set({ state: m })
            if (needTargetInit) {
              needTargetInit = false
              snapTargetToEe()
            }
            break
          case 'error':
            s.pushLog('error', `${m.code}: ${m.message}`)
            if (m.code === 'watchdog') needTargetInit = true
            break
          case 'warning':
            s.pushLog('warn', m.code)
            break
        }
      },
    })
    store.set({ send: (cmd) => conn.send(cmd) })
    return () => conn.dispose()
  }, [])
}
