// REST access to recorded episodes. Episodes are written by the backend only.
import { useTeleop } from '../stores/teleop'
import type { EpisodeSummary, Outcome, Trajectory } from '../networking/protocol'

async function json<T>(res: Response): Promise<T> {
  if (!res.ok) throw new Error(`${res.status} ${await res.text()}`)
  return (await res.json()) as T
}

const report = (what: string) => (e: unknown) => useTeleop.getState().pushLog('error', `${what}: ${String(e)}`)

export function refreshEpisodes(): void {
  fetch('/api/episodes')
    .then((r) => json<EpisodeSummary[]>(r))
    .then((episodes) => {
      const s = useTeleop.getState()
      const keep = s.selectedEpisode && episodes.some((e) => e.id === s.selectedEpisode)
      s.set({ episodes, ...(keep ? {} : { selectedEpisode: null, trajectory: null }) })
    })
    .catch(report('episode list'))
}

export function selectEpisode(id: string | null): void {
  const s = useTeleop.getState()
  if (id === null || id === s.selectedEpisode) {
    s.set({ selectedEpisode: null, trajectory: null })
    return
  }
  s.set({ selectedEpisode: id, trajectory: null })
  fetch(`/api/episodes/${id}/trajectory`)
    .then((r) => json<Trajectory>(r))
    .then((trajectory) => {
      if (useTeleop.getState().selectedEpisode === id) useTeleop.getState().set({ trajectory })
    })
    .catch(report('trajectory'))
}

export function setOutcome(id: string, outcome: Outcome): void {
  fetch(`/api/episodes/${id}`, { method: 'PATCH', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ outcome }) })
    .then((r) => json<EpisodeSummary>(r))
    .then(refreshEpisodes)
    .catch(report('label episode'))
}

export function deleteEpisode(id: string): void {
  fetch(`/api/episodes/${id}`, { method: 'DELETE' })
    .then((r) => json<unknown>(r))
    .then(() => {
      useTeleop.getState().pushLog('info', `deleted episode ${id}`)
      refreshEpisodes()
    })
    .catch(report('delete episode'))
}
