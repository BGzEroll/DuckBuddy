// Hamilton (w,x,y,z)：旋转矩阵的三列就是传感器正轴在参考系中的方向。
export function basis([w,x,y,z]) {
  const k = 2 / (w*w+x*x+y*y+z*z)
  return [
    [1-k*(y*y+z*z), k*(x*y+w*z), k*(x*z-w*y)],
    [k*(x*y-w*z), 1-k*(x*x+z*z), k*(y*z+w*x)],
    [k*(x*z+w*y), k*(y*z-w*x), 1-k*(x*x+y*y)]
  ]
}

const identity = basis([1,0,0,0])
const colors = ['#ff8881','#65e7b0','#72bbff']
const views = {orbit:[0.55,0.59], top:[0,Math.PI/2], front:[0,0]}
const width = 55, depth = 28, thickness = 1.6

// 两侧丝印预绘一次。+Z 为 IMU 面，−Z 为配电面，器件布局为示意。
function silkscreen(side) {
  const face = document.createElement('canvas')
  face.width = 1100
  face.height = 560
  const g = face.getContext('2d')
  g.scale(20,20)
  g.fillStyle = side > 0 ? '#12765e' : '#155b53'
  g.fillRect(0,0,width,depth)
  g.lineWidth = 0.2
  g.strokeStyle = '#96d9b5'
  g.strokeRect(0.6,0.6,53.8,26.8)
  g.strokeStyle = '#54ba902f'
  g.lineWidth = 0.42
  for (let i=0; i<9; i++) {
    g.beginPath()
    g.moveTo(2,8+i*1.4)
    g.lineTo(12+i,8+i*1.4)
    g.lineTo(18+i,2+i*1.4)
    g.lineTo(33+i,2+i*1.4)
    g.lineTo(42+i,11+i*1.4)
    g.lineTo(53,11+i*1.4)
    g.stroke()
  }
  const dot = (x,y,r,color)=>{
    g.fillStyle=color
    g.beginPath()
    g.arc(x,y,r,0,2*Math.PI)
    g.fill()
  }
  for (const x of [3.4,51.6]) for (const y of [3.4,24.6]) {
    dot(x,y,1.92,'#102c2a')
    dot(x,y,1.76,'#e9c77b')
    dot(x,y,1.12,'#101d27')
  }
  for (let i=0;i<4;i++) {
    dot(47,10+i*2.6,0.98,'#e9c77b')
    dot(47,10+i*2.6,0.47,'#102c2a')
  }
  g.fillStyle='#ecfff6'
  g.font='bold 3.9px sans-serif'
  g.fillText(side>0?'IMU':'PDB',7,6.2)
  g.font='bold 2.2px monospace'
  g.fillText(side>0?'+Z':'−Z',43,24.8)
  g.fillStyle='#f6d273'
  g.beginPath()
  g.moveTo(53.6,14); g.lineTo(50,11.8); g.lineTo(50,16.2); g.fill()
  for (let i=0;i<10;i++) {
    g.fillStyle='#d0dfc8'
    g.fillRect(8+i*2,22,1,2)
    g.fillStyle='#a98859'
    g.fillRect(8+i*2,22.4,1,1.2)
  }
  return face
}

export function attitudeView(canvas) {
  const ctx = canvas.getContext('2d')
  const textures = [silkscreen(-1),silkscreen(1)]
  const buttons = document.querySelectorAll('[data-view]')
  let [az,el] = views.orbit
  let frame, drag, axes, scale
  const mount=document.getElementById('mount')
  mount.value=localStorage.getItem('pdb-pin-axis') || '0'
  mount.onchange=()=>{
    schedule()
    localStorage.setItem('pdb-pin-axis',mount.value)
  }
  let prevTick
  function schedule() {
    if (!frame) frame = requestAnimationFrame(draw)
  }
  function setView(name) {
    if (name) [az,el] = views[name]
    for (const b of buttons) b.setAttribute('aria-pressed',b.dataset.view===name)
    schedule()
  }
  for (const b of buttons) b.onclick=()=>setView(b.dataset.view)
  canvas.onpointerdown=e=>{
    canvas.setPointerCapture(e.pointerId)
    drag=[e.clientX,e.clientY,az,el]
  }
  canvas.onpointermove=e=>{
    if (!drag) return
    az=drag[2]-(e.clientX-drag[0])*0.01
    el=Math.max(-Math.PI/2,Math.min(Math.PI/2,drag[3]+(e.clientY-drag[1])*0.01))
    setView()
  }
  canvas.onlostpointercapture=()=>{drag=null}
  new ResizeObserver(schedule).observe(canvas)

  function line(a,b,color,weight=1) {
    ctx.strokeStyle=color
    ctx.lineWidth=weight
    ctx.beginPath()
    ctx.moveTo(a[0],a[1]); ctx.lineTo(b[0],b[1]); ctx.stroke()
  }
  function polygon(points,color) {
    ctx.fillStyle=color
    ctx.beginPath()
    for (const p of points) ctx.lineTo(p[0],p[1])
    ctx.closePath()
    ctx.fill()
  }

  // 正交相机。第三个分量沿视线指向观察者，用于可见面判定和绘制顺序。
  function project([x,y,z]) {
    const along = x*Math.sin(az)-y*Math.cos(az)
    return [x*Math.cos(az)+y*Math.sin(az),
            along*Math.sin(el)-z*Math.cos(el),
            along*Math.cos(el)+z*Math.sin(el)]
  }

  function draw() {
    frame = 0
    const w=canvas.clientWidth, h=canvas.clientHeight, dpr=window.devicePixelRatio
    const pw=Math.round(w*dpr), ph=Math.round(h*dpr)
    if (canvas.width!==pw || canvas.height!==ph) {
      canvas.width=pw
      canvas.height=ph
    }
    ctx.setTransform(dpr,0,0,dpr,0,0)
    ctx.clearRect(0,0,w,h)
    ctx.translate(w/2,h/2+6)
    scale=Math.min((h-72)/68,(w-32)/74)
    const world=identity.map(project)
    const grid=(x,y)=>project([x*scale,y*scale,0])
    if (Math.abs(Math.sin(el))>0.06) {
      for (let i=-120;i<=120;i+=10) {
        const color=i?'#8dcadc12':'#8dcadc33'
        line(grid(-120,i),grid(120,i),color)
        line(grid(i,-120),grid(i,120),color)
      }
    } else {
      line([-w/2,0],[w/2,0],'#8dcadc33')
    }

    if (axes) {
      const local=axes.map(project)
      // 模型排针方向可绕传感器 Z 轴调整，原始传感器轴和四元数不变。
      const turn=Number(mount.value)
      const [x,y,z]=local
      const sides=[x,y,x.map(t=>-t),y.map(t=>-t)]
      drawBoard([sides[turn],sides[(turn+1)%4],z])
      const lengths=turn%2 ? [24,35,27] : [35,24,27]
      triad(local,lengths.map(n=>n*scale),false)
    }
    ctx.translate(-w/2+42,h/2-46)
    triad(world,[23,23,23],true)
  }

  function triad(v,lengths,small) {
    const origin=[0,0]
    ctx.textAlign='center'
    ctx.textBaseline='middle'
    ctx.font=small?'bold 11px monospace':'bold 14px monospace'
    for (let i=0;i<3;i++) {
      const [x,y]=v[i]
      const len=Math.hypot(x,y)
      if (len<0.12) continue
      const tip=[x*lengths[i],y*lengths[i]]
      const dx=x/len, dy=y/len
      const r=small?3:5
      const color=colors[i]
      line(origin,tip,'#0a1b24bb',small?3:4)
      line(origin,tip,color,small?1.5:2.3)
      polygon([[tip[0]+dx*r,tip[1]+dy*r],
               [tip[0]-(dx+dy)*r,tip[1]+(dx-dy)*r],
               [tip[0]-(dx-dy)*r,tip[1]-(dy+dx)*r]],color)
      const xLabel=tip[0]+dx*2.4*r, yLabel=tip[1]+dy*2.4*r
      ctx.lineWidth=3
      ctx.strokeStyle='#10212a'
      ctx.strokeText('XYZ'[i],xLabel,yLabel)
      ctx.fillStyle=color
      ctx.fillText('XYZ'[i],xLabel,yLabel)
    }
    ctx.fillStyle='#effffb'
    ctx.beginPath(); ctx.arc(0,0,small?2:3,0,Math.PI*2); ctx.fill()
  }

  const half=thickness/2
  const parts=[
    [-11,0,half+0.9,10,6,1.8,'#1b2a34','#0d1820'],
    [9,3,half+0.7,5,5,1.4,'#23343d','#101a24'],
    [-10,-4,-half-2.5,7,7,5,'#d9e4e2','#8297a3'],
    [0,-4,-half-2.5,7,7,5,'#d9e4e2','#8297a3'],
    [10,-4,-half-2.5,7,7,5,'#d9e4e2','#8297a3'],
    [19.5,0,-half-2,2.8,10.6,4,'#273a42','#0d1820']
  ]
  for (let j=0;j<10;j++) for (const y of [-3.7,3.7])
    parts.push([-15.5+j,y,half+0.25,0.56,1.4,0.5,'#c7d7d8','#768c91'])
  for(let j=0;j<4;j++)
    parts.push([19.5,-3.9+j*2.6,-half-6,0.8,0.8,4,'#ffd58a','#c69645'])

  function drawBoard([u,v,n]) {
    const at=(x,y,z)=>[0,1,2].map(i=>(x*u[i]+y*v[i]+z*n[i])*scale)
    function box([x,y,z,a,b,c,top,edge]) {
      const x0=x-a/2,x1=x+a/2,y0=y-b/2,y1=y+b/2,z0=z-c/2,z1=z+c/2
      const X=u[2]>0?x1:x0,Y=v[2]>0?y1:y0,Z=n[2]>0?z1:z0
      polygon([at(X,y0,z0),at(X,y1,z0),at(X,y1,z1),at(X,y0,z1)],edge)
      polygon([at(x0,Y,z0),at(x1,Y,z0),at(x1,Y,z1),at(x0,Y,z1)],edge)
      polygon([at(x0,y0,Z),at(x1,y0,Z),at(x1,y1,Z),at(x0,y1,Z)],top)
    }
    const side=n[2]>=0?1:-1
    const byDepth=(a,b)=>(a[0]-b[0])*u[2]+(a[1]-b[1])*v[2]+(a[2]-b[2])*n[2]
    parts.sort(byDepth)
    for (const part of parts) if (part[2]*side<0) box(part)
    box([0,0,0,width,depth,thickness,'#136a58','#b99e68'])
    if (Math.abs(n[2])>0.001) {
      const center=at(0,0,side*half)
      ctx.save()
      ctx.transform(scale*u[0],scale*u[1],-side*scale*v[0],-side*scale*v[1],center[0],center[1])
      ctx.drawImage(textures[side>0?1:0],-width/2,-depth/2,width,depth)
      ctx.restore()
    }
    for (const part of parts) if (part[2]*side>0) box(part)
  }

  return {
    setQuaternion(q,tick) {
      if (tick!==undefined && prevTick===tick) return
      prevTick=tick
      axes=basis(q)
      schedule()
    }
  }
}
