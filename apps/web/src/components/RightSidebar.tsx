import { JointPanel } from '../controls/JointPanel'
import { GripperPanel } from '../controls/GripperPanel'
import { CartesianPanel } from '../controls/CartesianPanel'
import { IkPanel } from '../controls/IkPanel'
import { WebcamPanel } from '../handtracking/WebcamPanel'
import { GamepadPanel } from '../controls/GamepadPanel'
import { TrajectoryPanel } from '../controls/TrajectoryPanel'
import { useTeleop } from '../stores/teleop'

export function RightSidebar() {
  const mode = useTeleop((s) => s.mode)
  return (
    <aside className="sidebar right">
      {mode === 'webcam' && <WebcamPanel />}
      {mode === 'gamepad' && <GamepadPanel />}
      {mode === 'trajectory' && <TrajectoryPanel />}
      <IkPanel />
      <CartesianPanel />
      <GripperPanel />
      <JointPanel />
    </aside>
  )
}
