import React, { Suspense, useEffect, useRef, useState } from 'react'
import { createRoot } from 'react-dom/client'
import { Canvas, useFrame, useThree } from '@react-three/fiber'
import { Bloom, EffectComposer, N8AO } from '@react-three/postprocessing'
import { CapsuleCollider, Physics, RigidBody } from '@react-three/rapier'
import { Box3, Group, Vector3 } from 'three'
import { Carrier, Drone, Sky } from './world'
import { Landscape } from './landscape'
import './style.css'

const move = new Vector3()
const look = new Vector3()
const view = new Vector3()
const overview = new Vector3(16, 10.7, 41)
const origin = new Vector3(0, -.55, -1.5)
const keys = new Set()
const controls = new Set(['KeyW', 'KeyA', 'KeyS', 'KeyD', 'KeyE', 'KeyC', 'Space', 'ShiftLeft', 'ShiftRight', 'ArrowLeft', 'ArrowRight', 'ArrowUp', 'ArrowDown', 'KeyQ', 'KeyR'])
const clamp = (n, lo, hi) => Math.max(lo, Math.min(hi, n))

function Pilot({ body, inspecting }) {
  const model = useRef()
  const left = useRef()
  const right = useRef()
  useFrame(({clock}, delta) => {
    const pilot = body.current
    if (!pilot) return
    const pos = pilot.translation()
    const velocity = pilot.linvel()
    const x = inspecting ? 0 : Number(keys.has('KeyD')) - Number(keys.has('KeyA'))
    const z = inspecting ? 0 : Number(keys.has('KeyS')) - Number(keys.has('KeyW'))
    move.set(x,0,z).normalize().multiplyScalar(keys.has('ShiftLeft') || keys.has('ShiftRight') ? 5.9 : 3.6)
    const jump = !inspecting && keys.delete('Space') && pos.y < .72 && Math.abs(velocity.y) < .25
    pilot.setLinvel({x:move.x, y:jump ? 4.3 : velocity.y, z:move.z}, true)
    if (pos.y < -8) {
      pilot.setTranslation({x:0,y:.82,z:9}, true)
      pilot.setLinvel({x:0,y:0,z:0}, true)
    }
    const moving = x || z
    const phase = moving ? Math.sin(clock.elapsedTime * 11) * .48 : 0
    if (moving) model.current.rotation.y = Math.atan2(x,z)
    const blend = 1 - Math.exp(-delta * 16)
    left.current.rotation.x += (phase - left.current.rotation.x) * blend
    right.current.rotation.x += (-phase - right.current.rotation.x) * blend
  })
  return <RigidBody position={[0,.85,9]} ref={body} colliders={false} enabledRotations={[false,false,false]}>
    <CapsuleCollider args={[.35,.26]} />
    <group ref={model} rotation={[0,Math.PI,0]}>
      <mesh position={[0,-.04,0]} castShadow><capsuleGeometry args={[.24,.3,4,12]} /><meshStandardMaterial color="#f08748" roughness={.65} /></mesh>
      <mesh position={[0,.38,0]} castShadow><sphereGeometry args={[.24,16,12]} /><meshStandardMaterial color="#fff3d8" roughness={.38} /></mesh>
      <mesh position={[0,.383,.146]} scale={[1,.7,.42]}><sphereGeometry args={[.209,16,10]} /><meshStandardMaterial color="#1c435b" metalness={.35} roughness={.24} /></mesh>
      <mesh position={[0,-.026,-.22]}><boxGeometry args={[.29,.37,.11]} /><meshStandardMaterial color="#52758c" /></mesh>
      {[-1,1].map((side,i) => <group key={side} ref={i ? right : left} position={[side*.112,-.25,0]}>
        <mesh position={[0,-.153,.04]}><boxGeometry args={[.15,.31,.19]} /><meshStandardMaterial color="#263c51" /></mesh>
        <mesh position={[side*.15,.29,0]} rotation={[0,0,side*.16]}><capsuleGeometry args={[.072,.24,3,8]} /><meshStandardMaterial color="#eed8a4" /></mesh>
      </group>)}
    </group>
  </RigidBody>
}

function Camera({ body, inspecting, simulation }) {
  const target = useRef(origin.clone())
  useFrame(({ camera }, delta) => {
    if (inspecting || !body.current) {
      view.copy(overview)
      look.set(0,3.3,-9)
      camera.up.set(simulation.current.bank*.55,1,0).normalize()
    } else {
      const player = body.current.translation()
      view.set(player.x+2.25, player.y+2.75, player.z+4.85)
      look.set(player.x, player.y+.25, player.z-.85)
      camera.up.set(0,1,0)
    }
    const blend = 1 - Math.exp(-delta * 6)
    camera.position.lerp(view, blend)
    target.current.lerp(look, blend)
    camera.lookAt(target.current)
  })
  return null
}

function Flight({ simulation }) {
  useFrame((_, elapsed) => {
    const dt = Math.min(elapsed,.05)
    const s = simulation.current
    const turn = Number(keys.has('ArrowRight')) - Number(keys.has('ArrowLeft'))
    const climb = Number(keys.has('ArrowUp')) - Number(keys.has('ArrowDown'))
    const throttle = Number(keys.has('KeyR')) - Number(keys.has('KeyQ'))
    s.bank += (turn*.37 - s.bank) * Math.min(1,dt*3)
    s.heading += s.bank * dt * 1.2
    s.altitude = clamp(s.altitude + climb*35*dt,260,1150)
    s.speed = clamp(s.speed + throttle*32*dt,35,135)
    s.east += Math.sin(s.heading)*s.speed*dt
    s.north -= Math.cos(s.heading)*s.speed*dt
    s.travel += s.speed*dt
  },-3)
  return null
}

function Patrol({ simulation, report }) {
  const sentries = useRef([])
  const intruders = useRef([])
  const shield = useRef()
  const previous = useRef('')
  const lastReport = useRef(-1)
  useFrame(({clock}, delta) => {
    const state = simulation.current
    state.time += Math.min(delta,.05)
    const elapsed = state.time
    const active = state.active
    const age = elapsed - state.started
    if (active && state.autoShield && age >= 3.1 && age < 6.8 && state.resolved.size < 3) {
      raiseShield(state)
    }
    const armed = elapsed < state.shieldUntil
    const time = clock.elapsedTime
    shield.current.visible = armed
    shield.current.material.opacity = .22 + .07 * Math.sin(time*6)
    sentries.current.forEach((drone,i) => {
      const phase = time*.55+i*Math.PI
      drone.position.set(10.2*Math.cos(phase), 1.2+.45*Math.sin(time*1.6+i), 10.5*Math.sin(phase))
      drone.rotation.y = -phase
    })
    intruders.current.forEach((drone,i) => {
      const progress = age - i*1.05
      drone.visible = active && progress >= 0 && !state.resolved.has(i)
      if (!drone.visible) return
      const direction = i === 1 ? 1 : -1
      const dist = Math.max(0, 23-progress*3.6)
      drone.position.set(dist*direction, 2.2+Math.sin(time*3+i)*.18, -6+i*5.5)
      if ((armed && dist < 12) || dist < 6.1) {
        state.resolved.add(i)
        if (armed) state.deflected++
        else state.integrity = Math.max(0, state.integrity-25)
        drone.visible = false
      }
    })
    if (state.active && state.resolved.size === 3) state.active = false
    if (elapsed - lastReport.current < .1) return
    lastReport.current = elapsed
    const snapshot = {
      integrity: state.integrity, deflected: state.deflected, active: state.active, armed,
      cooldown: Math.max(0, Math.ceil(state.cooldown - elapsed)),
      distance: (state.travel/1000).toFixed(1),
      altitude: Math.round(state.altitude),
      speed: Math.round(state.speed*3.6),
      heading: (Math.round(state.heading*180/Math.PI)%360+360)%360,
    }
    const serialized = JSON.stringify(snapshot)
    if (serialized !== previous.current) {
      previous.current = serialized
      report(snapshot)
    }
  })
  return <>
    <mesh ref={shield} position={[0,.62,0]} scale={[13.1,4.2,17.8]} visible={false}>
      <sphereGeometry args={[1,40,20]} />
      <meshBasicMaterial color="#60ecdc" transparent wireframe opacity={.24} depthWrite={false} />
    </mesh>
    {[0,1].map(i => <group key={i} ref={node => {sentries.current[i] = node}}><Drone /></group>)}
    {[0,1,2].map(i => <group key={i} visible={false} ref={node => {intruders.current[i] = node}}><Drone hostile /></group>)}
  </>
}

function Stats({ report }) {
  const last = useRef(-1)
  const { gl } = useThree()
  useEffect(() => {
    const previous = gl.info.autoReset
    gl.info.autoReset = false
    return () => { gl.info.autoReset = previous }
  }, [gl])
  useFrame(() => gl.info.reset(), -10)
  useFrame(({clock}) => {
    if (clock.elapsedTime - last.current < 1) return
    last.current = clock.elapsedTime
    report({ calls: gl.info.render.calls, triangles: gl.info.render.triangles, textures: gl.info.memory.textures })
  }, 2)
  return null
}

function DirectRender() {
  useFrame(({gl,scene,camera}) => gl.render(scene, camera), 1)
  return null
}

const World = React.memo(function World({ inspecting, simulation, report, stats, exterior, effects }) {
  const body = useRef()
  return <>
    <fogExp2 attach="fog" args={['#a3bac4',.00052]} />
    <hemisphereLight args={['#dceafb','#566370',1.76]} />
    <directionalLight position={[-15,21,-13]} intensity={2.45} color="#fff0d5" castShadow
      shadow-mapSize={[1024,1024]} shadow-camera-left={-18} shadow-camera-right={18}
      shadow-camera-top={20} shadow-camera-bottom={-20} shadow-normalBias={.035} />
    <Flight simulation={simulation} />
    <Landscape simulation={simulation} />
    <Sky simulation={simulation} />
    <Physics timeStep={1/60}>
      <Carrier exterior={exterior} />
      <Pilot body={body} inspecting={inspecting} />
    </Physics>
    <Camera body={body} inspecting={inspecting} simulation={simulation} />
    <Patrol simulation={simulation} report={report} />
    {effects ? <EffectComposer multisampling={0}>
      <N8AO intensity={1.1} aoRadius={.82} distanceFalloff={1.15} halfRes />
      <Bloom intensity={.45} luminanceThreshold={1.05} mipmapBlur />
    </EffectComposer> : <DirectRender />}
    <Stats report={stats} />
  </>
})

const reset = () => ({ time:0, travel:0, speed:72, heading:0, bank:0, altitude:420, east:0, north:0,
  autoShield:true, active:false, integrity:100, deflected:0, shieldUntil:0, cooldown:0, started:0, resolved:new Set() })

function raiseShield(state) {
  if (state.time < state.cooldown || !state.integrity) return
  state.shieldUntil = state.time+4.5
  state.cooldown = state.time+7
}

function App() {
  const [inspecting,setInspecting] = useState(true)
  const [snapshot,report] = useState({integrity:100,deflected:0,active:false,armed:false,cooldown:0,
    distance:'0.0',altitude:420,speed:259,heading:0})
  const [stats,setStats] = useState(null)
  const [effects,setEffects] = useState(false)
  const [exterior,setExterior] = useState(null)
  const [autoShield,setAutoShield] = useState(true)
  const [assetStatus,setAssetStatus] = useState('')
  const simulation = useRef(reset())
  const fileInput = useRef()
  const importSequence = useRef(0)
  const activate = () => raiseShield(simulation.current)
  const drill = () => {
    const state = simulation.current
    if (state.active) return
    if (!state.integrity) Object.assign(state, {integrity:100,deflected:0})
    state.started = state.time
    state.active = true
    state.resolved.clear()
  }
  useEffect(() => {
    const down = event => {
      if (event.target.closest?.('input, textarea, select') ||
          event.code === 'Space' && event.target.closest?.('button')) return
      if (!controls.has(event.code) || event.ctrlKey || event.metaKey || event.altKey) return
      event.preventDefault()
      keys.add(event.code)
      if (!event.repeat && event.code === 'KeyE') activate()
      if (!event.repeat && event.code === 'KeyC') setInspecting(value => !value)
    }
    const up = event => keys.delete(event.code)
    const blur = () => keys.clear()
    window.addEventListener('keydown',down)
    window.addEventListener('keyup',up)
    window.addEventListener('blur',blur)
    return () => {
      window.removeEventListener('keydown',down)
      window.removeEventListener('keyup',up)
      window.removeEventListener('blur',blur)
      keys.clear()
    }
  },[])
  useEffect(() => () => exterior?.traverse(node => {
    node.geometry?.dispose()
    for (const material of [node.material].flat()) {
      if (!material) continue
      Object.values(material).forEach(value => { if (value?.isTexture) value.dispose() })
      material.dispose()
    }
  }), [exterior])

  const importModel = async event => {
    const file = event.target.files[0]
    event.target.value = ''
    if (!file) return
    const sequence = ++importSequence.current
    setAssetStatus('FBX 읽는 중')
    try {
      const { FBXLoader } = await import('three/addons/loaders/FBXLoader.js')
      const model = new FBXLoader().parse(await file.arrayBuffer(), '')
      model.updateMatrixWorld(true)
      const bounds = new Box3().setFromObject(model)
      const size = bounds.getSize(new Vector3())
      const extent = Math.max(size.x,size.y,size.z)
      if (!Number.isFinite(extent) || extent <= 0) throw new Error('빈 FBX')
      if (sequence !== importSequence.current) return
      const center = bounds.getCenter(new Vector3())
      const base = new Group()
      base.add(model)
      base.scale.setScalar(32/extent)
      base.position.set(-center.x*32/extent, -.23-bounds.max.y*32/extent, -center.z*32/extent)
      setExterior(base)
      setAssetStatus(file.name)
    } catch {
      if (sequence === importSequence.current) setAssetStatus('FBX를 읽을 수 없음')
    }
  }
  return <main>
    <header className="masthead">
      <div className="mark" aria-hidden="true">⇑</div>
      <div><h1>상공 기지</h1><div className="subtitle">SKY CARRIER / WEB SIMULATION</div></div>
      <button className="quality" type="button" data-quality aria-pressed={effects}
        onClick={() => setEffects(value => !value)}>{effects ? '화질 우선' : '성능 우선'}</button>
    </header>
    <div className="layout">
      <section className="viewport" aria-label="공중항모 3D 시뮬레이션">
        <Canvas shadows dpr={effects ? [1,1.5] : 1} camera={{position:[16,10.7,41],fov:48,near:.25,far:4700}}
          gl={{antialias:true}} fallback={<p className="loading">이 브라우저에서 WebGL을 사용할 수 없습니다.</p>}>
          <Suspense fallback={null}>
            <World inspecting={inspecting} simulation={simulation} report={report} stats={setStats} exterior={exterior} effects={effects} />
          </Suspense>
        </Canvas>
        <div className="camera-pill"><i />{inspecting ? '항모 외부 시점' : '3인칭 갑판 시점'}</div>
        <dl className="flight-readout" aria-label="비행 계기">
          <div><dt>속도</dt><dd>{snapshot.speed} <small>km/h</small></dd></div>
          <div><dt>방위</dt><dd>{String(snapshot.heading).padStart(3,'0')}°</dd></div>
          <div><dt>고도</dt><dd>{snapshot.altitude} <small>m</small></dd></div>
        </dl>
        {!stats && <span className="loading">3D 환경 로딩 중</span>}
        <div className="view-switch" aria-label="카메라 전환">
          <button aria-pressed={inspecting} onClick={() => setInspecting(true)}>항모 보기</button>
          <button aria-pressed={!inspecting} onClick={() => setInspecting(false)}>갑판 탐색</button>
        </div>
      </section>
      <aside>
        <section className="panel">
          <h2>항모 상태</h2>
          <dl><div><dt>선체 상태</dt><dd>{snapshot.integrity}%</dd></div>
            <div><dt>차단한 드론</dt><dd>{snapshot.deflected}</dd></div>
            <div><dt>순항 거리</dt><dd>{snapshot.distance} km</dd></div></dl>
          <progress aria-label="선체 상태" value={snapshot.integrity} max="100" />
        </section>
        <section className="panel drill">
          <h2>방어 훈련</h2>
          <p>주황색 드론이 접근하면 항모가 실드를 가동한다. 직접 조작하려면 자동 방어를 끈다.</p>
          <button onClick={drill} disabled={snapshot.active || !stats}>{snapshot.active ? '훈련 진행 중' : '훈련 시작'}</button>
          <button onClick={activate} disabled={snapshot.cooldown > 0 || !stats || !snapshot.integrity}>
            {snapshot.armed ? '실드 작동 중' : snapshot.cooldown ? `재충전 ${snapshot.cooldown}초` : '실드 가동'} <kbd>E</kbd>
          </button>
          <label className="auto-shield"><input type="checkbox" checked={autoShield} onChange={event => {
            simulation.current.autoShield = event.target.checked
            setAutoShield(event.target.checked)
          }} /> 자동 방어</label>
          <p className="controls"><kbd>W A S D</kbd> 이동 <kbd>Shift</kbd> 달리기 <kbd>Space</kbd> 점프 <kbd>C</kbd> 시점</p>
          <p className="controls"><kbd>← →</kbd> 선회 <kbd>↑ ↓</kbd> 고도 <kbd>Q / R</kbd> 감속 / 가속</p>
        </section>
        <section className="panel asset">
          <h2>항모 외형</h2>
          <input type="file" ref={fileInput} accept=".fbx" hidden onChange={importModel} />
          <button onClick={() => fileInput.current.click()}>로컬 FBX 열기</button>
          {exterior && <button onClick={() => { importSequence.current++;setExterior(null);setAssetStatus('') }}>기본 외형</button>}
          <p aria-live="polite">{assetStatus || '기본 모델 · 오리지널 절차 생성'}</p>
        </section>
      </aside>
    </div>
    {stats && <footer>렌더링 통계 · 드로우 콜 {stats.calls} · 삼각형 {stats.triangles.toLocaleString()} · 텍스처 {stats.textures}</footer>}
  </main>
}

createRoot(document.getElementById('root')).render(<App />)
