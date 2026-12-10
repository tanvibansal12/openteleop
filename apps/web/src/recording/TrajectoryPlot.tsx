// Joint trajectories of the selected episode: measured (solid) vs commanded (dashed),
// each joint normalised to its own range so all joints share one plot.
import { useMemo } from 'react'
import { useTeleop } from '../stores/teleop'

const W = 600
const H = 100
const COLORS = ['#e5534b', '#57ab5a', '#539bf5', '#e0a33a', '#b083f0', '#39c5cf', '#d6d6d6']

export function TrajectoryPlot() {
  const traj = useTeleop((s) => s.trajectory)
  const caps = useTeleop((s) => s.caps)
  const pb = useTeleop((s) => s.state?.playback ?? null)
  const paths = useMemo(() => {
    if (!traj || traj.t.length < 2) return null
    const T = traj.t[traj.t.length - 1] || 1
    const nj = traj.joints.length
    return Array.from({ length: nj }, (_, j) => {
      const lim = caps?.robot_id === traj.robot_id ? caps.joints[j] : undefined
      const vals = traj.obs_q.map((q) => q[j]).concat(traj.action_q.map((q) => q[j]))
      const lo = lim?.lower ?? Math.min(...vals)
      const hi = lim?.upper ?? Math.max(...vals)
      const y = (v: number) => (H - 4 - ((v - lo) / (hi - lo || 1)) * (H - 8)).toFixed(1)
      const x = (t: number) => ((t / T) * W).toFixed(1)
      const line = (series: number[][]) => series.map((q, i) => `${i ? 'L' : 'M'}${x(traj.t[i])},${y(q[j])}`).join('')
      return { obs: line(traj.obs_q), cmd: line(traj.action_q), color: COLORS[j % COLORS.length], name: traj.joints[j] }
    })
  }, [traj, caps])
  if (!traj) return <div className="hint plot-empty">Select an episode to plot its joint trajectories and show its end-effector path.</div>
  const T = traj.t[traj.t.length - 1] || 1
  const head = pb && pb.episode_id === useTeleop.getState().selectedEpisode ? (pb.t / T) * W : null
  return (
    <div className="plot">
      <svg viewBox={`0 0 ${W} ${H}`} preserveAspectRatio="none">
        {paths?.map((p) => (
          <g key={p.name}>
            <path d={p.cmd} stroke={p.color} strokeWidth={1} strokeDasharray="3 3" opacity={0.45} fill="none" vectorEffect="non-scaling-stroke" />
            <path d={p.obs} stroke={p.color} strokeWidth={1.25} fill="none" vectorEffect="non-scaling-stroke" />
          </g>
        ))}
        {head !== null && <line x1={head} x2={head} y1={0} y2={H} stroke="#fff" strokeWidth={1} vectorEffect="non-scaling-stroke" />}
      </svg>
      <div className="legend mono">
        {paths?.map((p) => <span key={p.name} style={{ color: p.color }}>{p.name}</span>)}
        <span className="dim">solid = measured · dashed = commanded · 0–{T.toFixed(1)} s · normalised to joint limits</span>
      </div>
    </div>
  )
}
