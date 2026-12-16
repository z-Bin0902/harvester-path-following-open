import fs from 'node:fs'
import {pathToFileURL} from 'node:url'
const {marked}=await import(process.env.MARKED_PATH ? pathToFileURL(process.env.MARKED_PATH).href : 'marked')
const css=fs.readFileSync('style.css','utf8')
for (const file of ['结果报告','README']) {
  const nav=[]
  let html=marked.parse(fs.readFileSync(file+'.md','utf8'))
    .replaceAll('href="README.md"','href="README.html"')
    .replaceAll('href="结果报告.md"','href="结果报告.html"')
    .replaceAll('<table>','<div class="grid"><table>')
    .replaceAll('</table>','</table></div>')
    .replace(/<h2>(.+?)<\/h2>/g,(_,title)=>{
      const id='part'+(nav.length+1)
      nav.push('<a href="#'+id+'">'+title.split('　').at(-1).split('，')[0]+'</a>')
      return '<h2 id="'+id+'">'+title+'</h2>'
    })
  html=html.replace('<h2 id="part1">','<nav>'+nav.join('')+'</nav><h2 id="part1">')
  const heading=file=='结果报告'?'不同底盘共用的隐状态学习和控制':'复现实验'
  fs.writeFileSync(file+'.html','<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>'+heading+' · 收获机路径跟踪</title><style>'+css+'</style></head><body><header>收获机路径跟踪　/　速度与角速度请求仿真　/　2026.12.15</header>'+html+'</body></html>\n')
}
