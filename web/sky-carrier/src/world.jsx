import React, { useMemo, useRef } from 'react'
import { useFrame } from '@react-three/fiber'
import { CuboidCollider, RigidBody } from '@react-three/rapier'
import * as THREE from 'three'

const steel = new THREE.MeshStandardMaterial({ color: '#446779', metalness: .32, roughness: .51 })
const armor = new THREE.MeshStandardMaterial({ color: '#deecea', metalness: .19, roughness: .58 })
const navy = new THREE.MeshStandardMaterial({ color: '#172f42', roughness: .75 })
const orange = new THREE.MeshStandardMaterial({ color: '#ff7e4f', roughness: .58 })
const paint = new THREE.MeshBasicMaterial({ color: '#dce4cf' })
const deckPanel = new THREE.MeshStandardMaterial({ color: '#445864', roughness: .82 })
const light = new THREE.MeshBasicMaterial({ color: '#7ffff0', toneMapped: false })
const glass = new THREE.MeshStandardMaterial({ color: '#73c4e2', metalness: .5, roughness: .22 })

function Block({ size, material = steel, position, rotation, bevel = false }) {
  return <mesh position={position} rotation={rotation} material={material} castShadow={bevel} receiveShadow>
    <boxGeometry args={size} />
  </mesh>
}

function Plate({ points, y, depth, material }) {
  const geometry = useMemo(() => {
    const shape = new THREE.Shape(points.map(([x, z]) => new THREE.Vector2(x, -z)))
    return new THREE.ExtrudeGeometry(shape, { depth, bevelSize: .15, bevelThickness: .14, bevelSegments: 2, steps: 1 })
  }, [points, depth])
  return <mesh geometry={geometry} material={material} position={[0, y, 0]} rotation={[-Math.PI / 2, 0, 0]} castShadow receiveShadow />
}

const deck = [[-6.5,-12],[-4.9,-17],[4.9,-17],[6.5,-12],[6.5,11],[5,15],[-5,15],[-6.5,11]]
const hull = [[-3.7,-14],[-1.7,-17],[1.7,-17],[3.7,-14],[4.7,9],[3.5,14],[-3.5,14],[-4.7,9]]
const wing = [[-3.2,-7],[-12,-1],[-13.5,7],[-9.6,11],[-4,5],[4,5],[9.6,11],[13.5,7],[12,-1],[3.2,-7]]

function Hull() {
  const geometry = useMemo(() => {
    const rings = [[-4.5,.46,.74],[-3.45,.87,.92],[-1.93,1.17,1],[-.8,1,.99]]
    const vertices = rings.flatMap(([y,width,length]) => hull.flatMap(([x,z]) => [x*width,y,z*length]))
    const indices = []
    for (let row=0;row<rings.length-1;row++) {
      for (let i=0;i<hull.length;i++) {
        const a = row*hull.length+i
        const b = row*hull.length+(i+1)%hull.length
        const c = b+hull.length
        const d = a+hull.length
        indices.push(a,d,b,b,d,c)
      }
    }
    for (let i=1;i<hull.length-1;i++) indices.push(0,i,i+1,24,24+i+1,24+i)
    const shell = new THREE.BufferGeometry()
    shell.setAttribute('position',new THREE.Float32BufferAttribute(vertices,3))
    shell.setIndex(indices)
    const surface = shell.toNonIndexed()
    shell.dispose()
    surface.computeVertexNormals()
    return surface
  },[])
  return <mesh geometry={geometry} material={steel} castShadow receiveShadow />
}

function Turbine({ side }) {
  return <group position={[side * 9.1,-2.1,4.2]}>
    <mesh rotation={[Math.PI / 2,0,0]} material={steel} castShadow><cylinderGeometry args={[1.33,1.65,6.4,12]} /></mesh>
    <mesh position={[0,0,3.19]} material={navy}><torusGeometry args={[1.1,.23,8,24]} /></mesh>
    <mesh position={[0,0,3.28]} material={light}><circleGeometry args={[.93,24]} /></mesh>
    <Block position={[0,1.28,-.2]} size={[1.45,.32,5]} material={armor} />
    <Block position={[0,.34,2.87]} size={[2.3,.24,.45]} material={orange} />
  </group>
}

export function Carrier({ exterior }) {
  return <>
    <RigidBody type="fixed" colliders={false}>
      <CuboidCollider args={[6.2,.2,14.5]} position={[0,-.2,0]} />
      {[-1,1].map(side => <CuboidCollider key={side} args={[.18,.55,14.5]} position={[side*6.1,.55,0]} />)}
      {[-1,1].map(side => <CuboidCollider key={side} args={[6.1,.55,.16]} position={[0,.55,side*14.4]} />)}
      <CuboidCollider args={[1.15,1.3,3.2]} position={[-4.5,1.25,-3.2]} />
    </RigidBody>
    {exterior
      ? <primitive object={exterior} />
      : <>
          <Hull />
          <Plate points={wing} y={-2.3} depth={.6} material={armor} />
          <Plate points={deck} y={-.8} depth={.65} material={navy} />
          {[-1,1].map(side => <Turbine key={side} side={side} />)}
          {[-1,1].map(side => <group key={side} position={[side*4.53,-1.19,1.8]}>
            <Block size={[.34,.42,13.2]} material={armor} />
            {Array.from({length:12},(_,i) => <Block key={i} size={[.06,.14,.36]}
              position={[side*.19,.055,i*.89-4.9]} material={i%4===0 ? light : navy} />)}
          </group>)}
        </>}
    {[-1,1].map(side => <group key={side}>
      <Block position={[side*5.8,.018,0]} size={[.14,.028,27.5]} material={orange} />
      <Block position={[side*6.02,.37,0]} size={[.12,.12,27]} material={armor} />
      {Array.from({length:9}, (_, i) => <group key={i} position={[side*6,0,i*3.2-12.8]}>
        <Block position={[0,.24,0]} size={[.16,.5,.16]} material={steel} />
        <Block position={[-side*.38,.04,0]} size={[.12,.08,.3]} material={light} />
      </group>)}
    </group>)}
    {Array.from({length:13}, (_,i) => <Block key={i} position={[0,.014,i*2.05-12.3]} size={[.115,.026,.85]} material={paint} />)}
    {[-1,1].map(side => <group key={side}>
      {[1.2,5.2,9.2].map(z => <Block key={z} position={[side*3.65,.009,z]} size={[3.4,.018,3.75]} material={deckPanel} />)}
      {[11.4,12.2,13].map(z => <Block key={z} position={[side*2.9,.026,z]} size={[3.7,.025,.14]} material={paint} />)}
      {[-7.3,1.8,8.5].map(z => <group key={z} position={[side*5.44,-.32,z]}>
        <Block position={[0,0,0]} size={[.94,.45,1.28]} material={steel} />
        <Block position={[side*.48,.03,.02]} size={[.045,.21,.71]} material={light} />
      </group>)}
    </group>)}
    <Block position={[0,.011,-10.3]} size={[3.25,.022,3.25]} material={steel} />
    <mesh position={[0,.032,-10.3]} rotation={[-Math.PI/2,0,0]} material={paint}><ringGeometry args={[1.21,1.28,32]} /></mesh>
    <Block position={[-4.5,.72,-3.2]} size={[2.3,1.44,6.4]} material={steel} bevel />
    <Block position={[-4.5,1.56,-4.1]} size={[2.36,.38,2.9]} material={glass} bevel />
    <Block position={[-4.5,1.91,-4.1]} size={[2.56,.32,3.14]} material={armor} bevel />
    <Block position={[-4.93,2.65,-4.5]} size={[.13,1.2,.13]} material={navy} />
    <Block position={[-4.93,3.25,-4.5]} size={[.76,.15,.17]} material={orange} />
    <Block position={[-3.45,.75,-5.1]} size={[.12,.16,1.7]} material={light} />
    <Block position={[-4.55,.76,.035]} size={[1.78,1.16,.12]} material={navy} />
    {Array.from({length:6},(_,i) => <Block key={i} position={[-4.55,.32+i*.163,.108]}
      size={[1.66,.055,.035]} material={steel} />)}
    <Block position={[-3.25,.97,-.12]} size={[.22,.22,.22]} material={orange} />
    <Block position={[4.45,.35,-9.8]} size={[1.55,.7,2.35]} material={orange} bevel />
    <Block position={[4.45,.72,-9.8]} size={[1.55,.065,1.42]} material={armor} />
  </>
}

export function Sky({simulation}) {
  const clouds = useRef()
  const puffs = useMemo(() => {
    let seed = 24513
    const rand = () => ((seed = (1664525 * seed + 1013904223) >>> 0) / 4294967296)
    return Array.from({length:19}, () => {
      const x = rand()*300-150
      const y = -85-rand()*75
      const z = rand()*280-140
      const width = 12+rand()*24
      return Array.from({length:4}, (_,i) => [x+(i-1.5)*width*.65,y+rand()*2,z+rand()*7,width*(.55+rand()*.55)])
    }).flat()
  }, [])
  const transforms = useMemo(() => {
    const dummy = new THREE.Object3D()
    return puffs.map(([x,y,z,width]) => {
      dummy.position.set(x,y,z)
      dummy.scale.set(width,width*.33,width*.72)
      dummy.updateMatrix()
      return dummy.matrix.clone()
    })
  }, [puffs])
  useFrame(() => {
    clouds.current.position.x = -Math.sin(simulation.current.east/400)*52
    clouds.current.position.z = ((-simulation.current.north*.6 % 280) + 280)%280 - 90
  })
  return <group ref={clouds}>
    {[-280,0,280].map(offset => <instancedMesh key={offset} position={[0,0,offset]}
      args={[null,null,transforms.length]} ref={mesh => {
        if (!mesh) return
        transforms.forEach((matrix,i) => mesh.setMatrixAt(i,matrix))
        mesh.instanceMatrix.needsUpdate = true
        mesh.computeBoundingSphere()
      }}>
      <icosahedronGeometry args={[1,1]} />
      <meshStandardMaterial color="#edf6ff" roughness={1} />
    </instancedMesh>)}
  </group>
}

export function Drone({ hostile = false }) {
  return <group>
    <mesh rotation={[0,Math.PI/4,0]} material={hostile ? orange : armor}><octahedronGeometry args={[.51,0]} /></mesh>
    <Block size={[1.55,.13,.32]} position={[0,.02,0]} material={navy} />
    <Block size={[.6,.1,.09]} position={[0,.04,.34]} material={hostile ? orange : light} />
    {[-1,1].map(side => <mesh key={side} position={[side*.65,.04,0]} rotation={[-Math.PI/2,0,0]} material={hostile ? orange : light}><ringGeometry args={[.2,.26,16]} /></mesh>)}
  </group>
}
