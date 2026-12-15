// Wires the Connection to the store and handles target (re)initialisation.
import { useEffect } from 'react'
import { Connection } from './connection'
import { useTeleop } from '../stores/teleop'
import { snapTargetToEe } from '../controls/targetActions'
import type { RobotSummary, TaskSummary } from './protocol'
import { refreshEpisodes } from '../recording/api'

export function useBackend(): void {
  useEffect(() => {
    const store = useTeleop.getState()
    let needTargetInit = true
    let wasPlaying = false
    refreshEpisodes()
    fetch('/api/robots')
      .then((r) => r.json() as Promise<RobotSummary[]>)
      .then((robots) => store.set({ robots }))
      .catch((e: unknown) => store.pushLog('error', `robot list: ${String(e)}`))
    fetch('/api/tasks')
      .then((r) => r.json() as Promise<TaskSummary[]>)
      .then((tasks) => store.set({ tasks }))
      .catch((e: unknown) => store.pushLog('error', `task list: ${String(e)}`))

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
          case 'control_changed':
            s.pushLog('warn', m.owner === s.clientId ? 'you have control (robot stopped for the handover)' : `client ${m.owner} took control; this window is now view-only`)
            needTargetInit = true
            break
          case 'welcome':
          case 'robot_loaded':
            if (m.type === 'welcome') s.set({ clientId: m.client_id })
            s.set({ caps: m.capabilities, state: null, targets: {}, selectedArm: m.capabilities.arms[0]?.id ?? 'arm' })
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
            // Leaving replay restores the live sim: re-anchor the operator target on the real EE.
            if (wasPlaying && !m.playback) needTargetInit = true
            wasPlaying = m.playback !== null
            if (needTargetInit) {
              needTargetInit = false
              snapTargetToEe()
            }
            break
          case 'error':
            s.pushLog('error', `${m.code}: ${m.message}`)
            if (m.code.startsWith('trajectory_') || m.code === 'no_trajectory') s.set({ trajError: m.message })
            if (m.code === 'watchdog') needTargetInit = true
            break
          case 'recording_started':
            s.pushLog('info', `recording ${m.episode_id}`)
            break
          case 'episode_saved':
            s.pushLog('info', `saved ${m.episode.id} (${m.episode.duration_s.toFixed(1)} s, ${m.episode.outcome})`)
            refreshEpisodes()
            break
          case 'trajectory_accepted':
            s.set({ trajError: null })
            s.pushLog('info', `trajectory checked and started (${m.duration.toFixed(1)} s)`)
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
