import { JointPanel } from '../controls/JointPanel'
import { GripperPanel } from '../controls/GripperPanel'
import { CartesianPanel } from '../controls/CartesianPanel'
import { IkPanel } from '../controls/IkPanel'

export function RightSidebar() {
  return (
    <aside className="sidebar right">
      <IkPanel />
      <CartesianPanel />
      <GripperPanel />
      <JointPanel />
    </aside>
  )
}
