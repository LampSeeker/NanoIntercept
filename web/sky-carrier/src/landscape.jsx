import React, { useMemo, useRef } from 'react'
import { useFrame } from '@react-three/fiber'
import { BackSide, Color, PlaneGeometry, Vector3 } from 'three'

function hash(x, z) {
  const n = Math.sin(x * 127.1 + z * 311.7) * 43758.5453
  return n - Math.floor(n)
}

function noise(x, z) {
  const u = Math.floor(x)
  const v = Math.floor(z)
  let a = x - u
  let b = z - v
  a *= a * (3 - 2 * a)
  b *= b * (3 - 2 * b)
  const near = hash(u, v) * (1 - a) + hash(u + 1, v) * a
  const far = hash(u, v + 1) * (1 - a) + hash(u + 1, v + 1) * a
  return near * (1 - b) + far * b
}

function elevation(x,z) {
  const ridge = 1 - Math.abs(noise(x/460,z/460)*2-1)
  const land = noise(x/1050+8,z/900+13)
  return 115*land + 225*ridge*ridge*land + 43*noise(x/126,z/138)
    + 13*noise(x/42,z/38) - 113
}

const skyShader = {
  uniforms: { sun: { value: new Vector3(-.64,.35,-.69).normalize() } },
  vertexShader: `
    varying vec3 ray;
    void main(){
      ray = position;
      gl_Position = projectionMatrix * modelViewMatrix * vec4(position,1.);
    }`,
  fragmentShader: `
    varying vec3 ray;
    uniform vec3 sun;
    void main(){
      vec3 v = normalize(ray);
      float height = max(v.y,0.);
      vec3 air = mix(vec3(.63,.78,.83), vec3(.09,.30,.52), pow(height,.53));
      float align = max(dot(v,sun),0.);
      air += vec3(.27,.15,.06)*pow(align,8.);
      air += vec3(.84,.64,.43)*pow(align,1200.);
      gl_FragColor = vec4(air,1.);
      #include <tonemapping_fragment>
      #include <colorspace_fragment>
    }`,
}

export function Landscape({simulation}) {
  const landscape = useRef()
  const earth = useRef()
  const atmosphere = useRef()
  const sea = useRef()
  const geometry = useMemo(() => {
    const mesh = new PlaneGeometry(8800,8800,128,128)
    mesh.rotateX(-Math.PI/2)
    updateTerrain(mesh,0,0)
    return mesh
  },[])
  const tile = useRef([0,0])
  useFrame(({camera}) => {
    atmosphere.current.position.copy(camera.position)
    const {east,north,altitude} = simulation.current
    const x = Math.round(east/800)*800
    const z = Math.round(north/800)*800
    if (x !== tile.current[0] || z !== tile.current[1]) {
      tile.current = [x,z]
      updateTerrain(geometry,x,z)
    }
    landscape.current.position.set(x-east,-altitude,z-north)
    earth.current.rotation.y = simulation.current.heading
    sea.current.position.y = -altitude + .35
  })
  return <>
    <mesh ref={atmosphere} frustumCulled={false} renderOrder={-10}>
      <sphereGeometry args={[4400,24,16]} />
      <shaderMaterial {...skyShader} side={BackSide} depthWrite={false} />
    </mesh>
    <group ref={earth}>
      <mesh ref={landscape} geometry={geometry} position={[0,-420,0]}>
        <meshStandardMaterial vertexColors roughness={.93} />
      </mesh>
      <mesh ref={sea} position={[0,-419.65,0]} rotation={[-Math.PI/2,0,0]}>
        <planeGeometry args={[12000,12000]} />
        <meshStandardMaterial color="#315e72" roughness={.44} metalness={.24} />
      </mesh>
    </group>
  </>
}

function updateTerrain(mesh, ox, oz) {
  const position = mesh.attributes.position
  if (!mesh.attributes.color) mesh.setAttribute('color',position.clone())
  const colors = mesh.attributes.color
  const shore = new Color('#9b9d81')
  const green = new Color('#708269')
  const dark = new Color('#3e5945')
  const rock = new Color('#a0a3a1')
  const snow = new Color('#dce0dc')
  const pixel = new Color()
  for (let i=0;i<position.count;i++) {
    const x = position.getX(i)+ox
    const z = position.getZ(i)+oz
    const h = elevation(x,z)
    position.setY(i,h)
    const slope = Math.abs(h-elevation(x+23,z))+Math.abs(h-elevation(x,z+23))
    pixel.copy(shore).lerp(green,Math.min(1,Math.max(0,(h-2)/28)))
    pixel.lerp(dark,.55*noise(x/88,z/88))
    pixel.lerp(rock,Math.min(.86,Math.max(0,(h-67)/95)+slope/47))
    pixel.lerp(snow,Math.min(.88,Math.max(0,(h-121)/107)))
    colors.setXYZ(i,pixel.r,pixel.g,pixel.b)
  }
  position.needsUpdate = colors.needsUpdate = true
  mesh.computeVertexNormals()
  mesh.computeBoundingSphere()
}
