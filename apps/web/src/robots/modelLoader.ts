// Builds Three.js geometry from the compiled MuJoCo model exported by the backend.
// One Group per MuJoCo body; geoms are static children at their body-relative pose.
// Body world poses are applied every frame from streamed state (never computed here).
import * as THREE from 'three'

export interface GeomDesc {
  id: number
  name: string
  body: number
  type: 'plane' | 'sphere' | 'capsule' | 'ellipsoid' | 'cylinder' | 'box' | 'mesh'
  size: [number, number, number]
  pos: [number, number, number]
  quat: [number, number, number, number] // w x y z
  rgba: [number, number, number, number]
  group: number
  mesh: number
  collides: boolean
}

export interface ModelDesc {
  bodies: { id: number; name: string; parent: number }[]
  geoms: GeomDesc[]
  meshes: { id: number; vert_offset: number; vert_count: number; face_offset: number; face_count: number }[]
  blob: { vert_floats: number; face_ints: number }
}

export interface LoadedModel {
  desc: ModelDesc
  bodyGroups: THREE.Group[]
  /** Geoms considered "collision" (group >= 3); toggled by the UI. */
  collisionMeshes: THREE.Mesh[]
  dispose(): void
}

export const wxyzToThree = (q: ArrayLike<number>, o = 0) => new THREE.Quaternion(q[o + 1], q[o + 2], q[o + 3], q[o])

function meshGeometry(desc: ModelDesc, meshId: number, verts: Float32Array, faces: Uint32Array): THREE.BufferGeometry {
  const m = desc.meshes[meshId]
  const g = new THREE.BufferGeometry()
  g.setAttribute('position', new THREE.BufferAttribute(verts.slice(m.vert_offset * 3, (m.vert_offset + m.vert_count) * 3), 3))
  g.setIndex(new THREE.BufferAttribute(faces.slice(m.face_offset * 3, (m.face_offset + m.face_count) * 3), 1))
  // MuJoCo welds vertices; flat shading avoids smeared normals across hard CAD edges.
  const flat = g.toNonIndexed()
  g.dispose()
  flat.computeVertexNormals()
  return flat
}

function primitiveGeometry(gd: GeomDesc): THREE.BufferGeometry | null {
  const [a, b, c] = gd.size
  switch (gd.type) {
    case 'box':
      return new THREE.BoxGeometry(2 * a, 2 * b, 2 * c)
    case 'sphere':
      return new THREE.SphereGeometry(a, 24, 16)
    case 'ellipsoid':
      return new THREE.SphereGeometry(1, 24, 16).scale(a, b, c)
    case 'cylinder': // MuJoCo: along local z, size = (radius, half-length); Three: along y
      return new THREE.CylinderGeometry(a, a, 2 * b, 24).rotateX(Math.PI / 2)
    case 'capsule':
      return new THREE.CapsuleGeometry(a, 2 * b, 8, 16).rotateX(Math.PI / 2)
    default:
      return null // planes are drawn by the viewport grid
  }
}

export async function loadModel(robotId: string, scene: string, signal: AbortSignal): Promise<LoadedModel> {
  const base = `/api/robots/${robotId}/scenes/${scene}`
  const [descRes, blobRes] = await Promise.all([fetch(`${base}/model`, { signal }), fetch(`${base}/meshes.bin`, { signal })])
  if (!descRes.ok || !blobRes.ok) throw new Error(`model fetch failed (${descRes.status}/${blobRes.status})`)
  const desc = (await descRes.json()) as ModelDesc
  const buf = await blobRes.arrayBuffer()
  const verts = new Float32Array(buf, 0, desc.blob.vert_floats)
  const faces = new Uint32Array(buf, desc.blob.vert_floats * 4, desc.blob.face_ints)

  const meshCache = new Map<number, THREE.BufferGeometry>()
  const bodyGroups = desc.bodies.map((b) => {
    const g = new THREE.Group()
    g.name = b.name
    g.userData.bodyId = b.id
    g.matrixAutoUpdate = true
    return g
  })
  const collisionMeshes: THREE.Mesh[] = []
  const disposables: { dispose(): void }[] = []

  for (const gd of desc.geoms) {
    let geom: THREE.BufferGeometry | null
    if (gd.type === 'mesh') {
      geom = meshCache.get(gd.mesh) ?? meshGeometry(desc, gd.mesh, verts, faces)
      meshCache.set(gd.mesh, geom)
    } else {
      geom = primitiveGeometry(gd)
      if (geom) disposables.push(geom)
    }
    if (!geom) continue
    const isCollision = gd.group >= 3
    const [r, g, b, alpha] = gd.rgba
    const mat = isCollision
      ? new THREE.MeshBasicMaterial({ color: 0xff4d4d, wireframe: true, transparent: true, opacity: 0.35 })
      : new THREE.MeshStandardMaterial({ color: new THREE.Color(r, g, b), roughness: 0.65, metalness: 0.05, transparent: alpha < 1, opacity: alpha, flatShading: true })
    disposables.push(mat)
    const mesh = new THREE.Mesh(geom, mat)
    mesh.position.set(...gd.pos)
    mesh.quaternion.copy(wxyzToThree(gd.quat))
    mesh.userData = { geomId: gd.id, bodyId: gd.body, collision: isCollision }
    mesh.castShadow = !isCollision
    mesh.receiveShadow = !isCollision
    if (isCollision) {
      mesh.visible = false
      collisionMeshes.push(mesh)
    }
    bodyGroups[gd.body].add(mesh)
  }
  for (const g of meshCache.values()) disposables.push(g)

  return {
    desc,
    bodyGroups,
    collisionMeshes,
    dispose: () => disposables.forEach((d) => d.dispose()),
  }
}

/** Ids of `root` and all of its descendants. */
export function subtree(desc: ModelDesc, rootName: string): Set<number> {
  const root = desc.bodies.find((b) => b.name === rootName)
  const out = new Set<number>()
  if (!root) return out
  out.add(root.id)
  // Bodies are topologically ordered in MuJoCo (parent id < child id).
  for (const b of desc.bodies) if (out.has(b.parent) && b.id !== 0) out.add(b.id)
  return out
}
