import fs from 'node:fs/promises';
import path from 'node:path';
import { Workbook, SpreadsheetFile } from '@oai/artifact-tool';

const [inputPath, destination, previewDir] = process.argv.slice(2);
const input = JSON.parse(await fs.readFile(inputPath, 'utf8'));
const book = Workbook.create();
const summary = book.worksheets.add('对照结果');
const phases = book.worksheets.add('逐场分阶段误差');
const runs = book.worksheets.add('整场运行与工况');
const font = 'Arial Unicode MS';
const teal = '#24635A';
const colour = { name: font, size: 10, color: '#193630' };

function compact(range, px) {
  range.format.verticalAlignment='center';
  range.format.rowHeightPx=px;
}
function heading(range) {
  range.format.fill=teal;
  range.format.font={...colour,bold:true,color:'#FFFFFF'};
  range.format.horizontalAlignment='center';
  compact(range,32);
}
function width(sheet, widths) {
  widths.forEach((w, i) => {sheet.getCell(0,i).format.columnWidthPx=w;});
}
function put(sheet, label, header, rows, widths) {
  const area=sheet.getRangeByIndexes(0,0,rows.length+1,header.length);
  area.values=[header,...rows];
  area.format.font=colour;
  compact(area,23);
  width(sheet,widths);
  const table=sheet.tables.add(area,true,label);
  table.style='TableStyleLight9';
  table.showFilterButton=true;
  heading(area.getRow(0));
  sheet.freezePanes.freezeRows(1);
  sheet.showGridLines=false;
}
function strip(sheet, address, text, size=10) {
  const range=sheet.getRange(address);
  range.merge();
  range.values=[[text]];
  range.format.font={...colour,size,bold:size>10};
}

put(phases,'PhaseResults',
  ['工况编号','路径','目标车速 (m/s)','初始横偏 (cm)','初始航向差 (°)','阶段','Fixed-MPC (cm)','MHE-MPC (cm)','RL (cm)','RL 减 Fixed (cm)','RL 减 MHE (cm)','完整控制器数','论文 48 组','留出 H 组','RL 与 Fixed 完整数','RL 与 MHE 完整数'],
  input.phases,[300,102,132,129,135,138,144,144,104,154,154,136,100,100,155,155]);
const end=input.phases.length+1;
const delta = row => [
  `=IF(COUNT(G${row},I${row})=2,I${row}-G${row},"")`,
  `=IF(COUNT(H${row}:I${row})=2,I${row}-H${row},"")`,`=COUNT(G${row}:I${row})`
];
phases.getRange('J2:L'+end).formulas=input.phases.map((_,i)=>delta(i+2));
phases.getRange('O2:P'+end).formulas=input.phases.map((_,i)=>
  ['=COUNT(G'+(i+2)+',I'+(i+2)+')','=COUNT(H'+(i+2)+':I'+(i+2)+')']);
phases.getRange('G2:K'+end).setNumberFormat('0.00');
phases.getRange('C2:C'+end).setNumberFormat('0.00');
phases.getRange('D2:E'+end).setNumberFormat('0.0');
put(runs,'CompletedRuns',
  ['工况编号','路径','目标车速 (m/s)','控制器','到达终点 (1/0)','有轨迹 (1/0)','完成且无异常 (1/0)','回退拍数','故障拍数','超限计数','终止原因','终止时间 (s)','初始横偏 (cm)','初始航向差 (°)','初始载荷 (kg)','载荷与外力型式','轮胎刚度/名义值','执行器频率 (rad/s)','执行器阻尼比','MPC 先验','纵向力幅值 (N)','单脉冲侧向力 (N)','单脉冲起始 (s)','所属试验组','逐场对照图页码'],
  input.runs,[300,103,128,130,137,128,169,96,96,96,213,127,134,132,129,238,148,166,132,106,147,155,149,278,152]);
runs.getRange('C2:C'+(input.runs.length+1)).setNumberFormat('0.00');
runs.getRange('L2:N'+(input.runs.length+1)).setNumberFormat('0.00');
runs.getRange('Q2:S'+(input.runs.length+1)).setNumberFormat('0.000');

summary.showGridLines=false;
summary.tabColor=teal;
width(summary,[168,125,135,98,114,114,97,136,136]);
const face=summary.getRange('A1:I41');
face.format.font=colour;compact(face,25);
strip(summary,'A2:I2','定版三控制器的同场复验',16);
summary.getRange('A2:I2').format.rowHeightPx=34;
summary.getRange('A3:I3').format.borders={bottom:{style:'thin',color:teal}};
strip(summary,'A4:I4',input.scenarios+' 个工况  ·  横向误差 RMS 单位为厘米。各工况等权，三者都完整经过相应阶段才计入均值。');
const hdr=['试验组','目标车速','阶段','共同场数','Fixed-MPC','MHE-MPC','RL','RL 减 Fixed','RL 减 MHE'];
summary.getRange('A6:I6').values=[hdr];heading(summary.getRange('A6:I6'));
const ref=(column)=>"'逐场分阶段误差'!$"+column+'$2:$'+column+'$'+end;
for(let i=0;i<input.summary.length;i++) {
  const [group,phase]=input.summary[i], n=i+7;
  const isPaper=group==='paper';
  summary.getRange('A'+n+':C'+n).values=[[isPaper?'论文主矩阵':'参数匹配双 Ω',isPaper?'四档合计':'2.0 m/s',phase]];
  const criteria=[ref(isPaper?'M':'N'),'1',ref('C'),isPaper?'">0"':'2',ref('F'),'C'+n,ref('L'),'3'].join(',');
  const f=['=COUNTIFS('+criteria+')',...['G','H','I'].map(c=>'=IF(D'+n+'=0,"",SUMIFS('+ref(c)+','+criteria+')/D'+n+')'),
    '=IF(D'+n+'=0,"",G'+n+'-E'+n+')','=IF(D'+n+'=0,"",G'+n+'-F'+n+')'];
  summary.getRange('D'+n+':I'+n).formulas=[f];
}
summary.getRange('E7:I'+(input.summary.length+6)).setNumberFormat('0.00');
strip(summary,'A16:I16','运行完成与异常',13);
const hdr2=['控制器','运行次数','有轨迹','到达终点','无异常完成','有回退的运行','有超限的运行'];
summary.getRange('A18:G18').values=[hdr2];heading(summary.getRange('A18:G18'));
const last=input.runs.length+1;
const rr=c=>"'整场运行与工况'!$"+c+'$2:$'+c+'$'+last;
for(const [i,arm] of ['Fixed-MPC','MHE-MPC','RL（ppo15）'].entries()) {
  const n=19+i;
  summary.getRange('A'+n).values=[[arm]];
  const count=(column,criterion)=>'=COUNTIFS('+rr('D')+',A'+n+','+rr(column)+','+criterion+')';
  summary.getRange('B'+n+':G'+n).formulas=[['=COUNTIFS('+rr('D')+',A'+n+')',count('F','1'),count('E','1'),count('G','1'),count('H','">0"'),count('J','">0"')]];
}
strip(summary,'A23:I23','上线取起步后前 6 s。稳定直线扣除上线、转弯和出弯窗。出弯取进入直线后的前 30 拍。');
strip(summary,'A24:I24','误差差值小于零表示 RL 更准。逐场表空白表示无完整阶段或路径不包含该阶段。');
strip(summary,'A25:I25','本次用同一套 PPO 第 15 轮权重控制全部车速，含速度波动。三者都受相同后轮转角与速率约束。');
strip(summary,'A26:I26','工况表末列给出该工况在《逐场对照图》中的页码。原始轨迹按工况编号和控制器追溯。');
if(input.pairs.length){
  strip(summary,'A28:I28','2.0 m/s 留出双 Ω · RL 与两套 MPC 分别配对',13);
  summary.getRange('A30:G30').values=[['阶段','比较对象','配对场数','RL (cm)','对照 (cm)','差值 (cm)','RL 更准场数']];
  heading(summary.getRange('A30:G30'));
  for(const [i,pair] of input.pairs.entries()){
    const [phase,other]=pair,n=31+i,fixed=other==='Fixed-MPC';
    summary.getRange('A'+n+':B'+n).values=[[phase,other]];
    const criteria=[ref('N'),'1',ref('C'),'2',ref('F'),'A'+n,ref(fixed?'O':'P'),'2'].join(',');
    const avg=c=>'=IF(C'+n+'=0,"",SUMIFS('+ref(c)+','+criteria+')/C'+n+')';
    summary.getRange('C'+n+':G'+n).formulas=[['=COUNTIFS('+criteria+')',avg('I'),avg(fixed?'G':'H'),
      '=IF(C'+n+'=0,"",D'+n+'-E'+n+')','=COUNTIFS('+criteria+','+ref(fixed?'J':'K')+',"<-0.000001")']];
  }
  summary.getRange('D31:F'+(30+input.pairs.length)).setNumberFormat('0.00');
  strip(summary,'A40:I40','两两比较保留该对控制器均完成阶段的场景。第三个控制器提前终止的场景也可计入这一对。');
}

book.recalculate();
for(let i=0;i<input.summary.length;i++) {
  const vals=summary.getRange('D'+(i+7)+':G'+(i+7)).values[0], expected=input.summary[i].slice(2);
  if(!vals.every((x,j)=>expected[j]==null ? (x==='' || x==null) : typeof x==='number' && Math.abs(x-expected[j])<1e-7))
    throw new Error('Phase calculation failed: '+JSON.stringify({vals,expected}));
}
for(let i=0;i<3;i++) {
  const vals=summary.getRange('B'+(19+i)+':G'+(19+i)).values[0];
  const actual=input.stats[i], expected=['planned','known','complete','safe','fallback_runs','constraint_runs'].map(k=>actual[k]);
  if(!vals.every((x,j)=>x===expected[j]))throw new Error('Completion calculation failed: '+JSON.stringify({vals,expected}));
}
for(const [i,pair] of input.pairs.entries()){
  const vals=summary.getRange('C'+(31+i)+':G'+(31+i)).values[0];
  if(!vals.every((v,k)=>typeof v==='number' && Math.abs(v-pair[k+2])<1e-7))
    throw new Error('Pairwise calculation failed: '+JSON.stringify({vals,pair}));
}
await book.inspect({kind:'region',sheetId:summary.name,range:'A6:I14',tableMaxRows:9,tableMaxCols:9,maxChars:2200});
await fs.mkdir(previewDir,{recursive:true});
for(const [i,[sheet,range]] of [[summary,'A1:I26'],[phases,'A1:N8'],[runs,'A1:J8']].entries()){
  const img=await book.render({sheetName:sheet.name,range,scale:1});
  await fs.writeFile(path.join(previewDir,'sheet'+i+'.png'),new Uint8Array(await img.arrayBuffer()));
}
if(input.pairs.length){
  const img=await book.render({sheetName:summary.name,range:'A28:G40',scale:1});
  await fs.writeFile(path.join(previewDir,'pairs.png'),new Uint8Array(await img.arrayBuffer()));
}
const xlsx=await SpreadsheetFile.exportXlsx(book);
await xlsx.save(destination);
console.log('Workbook verified',input.scenarios,'scenarios and',input.runs.length,'runs.');
