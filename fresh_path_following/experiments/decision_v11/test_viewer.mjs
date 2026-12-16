// Run the real unbundled selectors and drawing code against in-memory DOM elements.
import fs from 'node:fs'
import assert from 'node:assert/strict'
import vm from 'node:vm'
const html=fs.readFileSync('逐场对照.html','utf8')
const ids=[...html.matchAll(/id="(\w+)"/g)].map(z=>z[1])
let points=0
const graphics=new Proxy({}, {get:(t,k)=> (...args)=>{for(let a of args)if(typeof a==='number')assert(Number.isFinite(a));if(k==='lineTo')points++}})
const make=()=>({value:'',style:{},children:[],clientWidth:390,clientHeight:240,
  getContext(){return graphics},append(...v){this.children.push(...v)},insertCell(){let cell=make();this.append(cell);return cell},
  replaceChildren(...v){this.children=v;if(v.length)this.value=v[0].value}})
const elements=Object.fromEntries(ids.map(i=>[i,make()]))
elements.packed.textContent=html.split('application/octet-stream">')[1].split('</script>')[0]
const context=vm.createContext({console,Blob,Response,DecompressionStream,atob,Uint8Array,
  Option:function(label,value){this.label=label;this.value=value},
  window:{devicePixelRatio:2,addEventListener(){}},
  document:{createElement:make,getElementById:k=>{assert(elements[k],k);return elements[k]}}})
await vm.runInContext(html.split('<script>')[1].split('</script>')[0],context)
assert.equal(vm.runInContext('data.cases.length',context),96)
const {env,road,seed,rows,switches}=elements
let n=0
for(const entry of env.children){
 env.value=entry.value;env.onchange()
 for(const r of road.children){
  road.value=r.value;road.onchange()
  for(const s of seed.children){
   seed.value=s.value;seed.onchange()
   let a=rows.children.length;assert(a>1)
   const control=switches.children.find(c=>c.children[0].checked).children[0];control.checked=false;control.onchange();assert.equal(rows.children.length,a-1)
   control.checked=true;control.onchange();assert.equal(rows.children.length,a);n++
  }
 }
}
assert.equal(n,96);console.log('PASS viewer',n,points)
