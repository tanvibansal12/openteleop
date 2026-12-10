import { TopBar } from './components/TopBar'
import { LeftSidebar } from './components/LeftSidebar'
import { RightSidebar } from './components/RightSidebar'
import { BottomBar } from './components/BottomBar'
import { Viewport } from './workspace/Viewport'
import { useBackend } from './networking/useBackend'
import { useKeyboard } from './controls/useKeyboard'

export default function App() {
  useBackend()
  useKeyboard()
  return (
    <div className="app">
      <TopBar />
      <LeftSidebar />
      <Viewport />
      <RightSidebar />
      <BottomBar />
    </div>
  )
}
