const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const modulePath = path.resolve(__dirname, '../../data/www/activity-log.js');
assert.ok(fs.existsSync(modulePath), 'Activity grouping module must exist');
const { createModel } = require(modulePath);
const model = createModel(40);
const detailed = 'Cross-val: Gran=8.80 Endpoint=8.77 diff=0.02 dKH';
model.replace([
  {t:'msg',text:'Boot complete',ts:100,measurement:0},
  {t:'msg',text:'Measurement started',ts:101,measurement:11},
  {t:'msg',text:detailed,ts:102,measurement:11},
  {t:'msg',text:'Done! (26m 34s)',ts:103,measurement:11},
  {t:'error',text:'Measurement flagged; control unchanged',ts:104,measurement:11},
  {t:'msg',text:'MQTT config changed. Reboot to apply.',ts:105,measurement:0},
  {t:'msg',text:'Measurement started',ts:106,measurement:12}
]);
let groups=model.groups();
assert.deepEqual(groups.map(g=>g.measurement),[12,0,11,0], 'Keep general events outside measurements and newest groups first');
assert.deepEqual(groups[2].entries.map(e=>e.text),['Measurement flagged; control unchanged','Done! (26m 34s)',detailed,'Measurement started']);
assert.equal(groups[2].entries[2].ts,102);
model.append({t:'msg',text:'Precision test 2/3: 8.79 dKH',ts:107,measurement:12});
assert.equal(model.groups()[0].entries.length,2, 'Live entries join the same run');
model.append({t:'msg',text:'old firmware event',ts:108});
assert.equal(model.groups()[0].measurement,0, 'Do not invent measurement boundaries for legacy messages');
model.replace([]);assert.equal(model.groups().length,0,'Empty reconnect snapshots clear stale entries');
const long='Warning: '+ 'pH 7.65 / R²=0.993 — '.repeat(15);
model.append({t:'error',text:long,ts:200,measurement:19});
assert.equal(model.groups()[0].entries[0].text,long,'Preserve full text, Unicode and numbers');
model.append({t:'msg',text:'<img src=x onerror=alert(1)>',ts:201,measurement:19});
assert.equal(model.groups()[0].entries[0].text,'<img src=x onerror=alert(1)>');
const small=createModel(3);
for(let i=0;i<5;i++)small.append({t:'msg',text:String(i),ts:i,measurement:i<4?1:2});
assert.deepEqual(small.groups().flatMap(g=>g.entries.map(e=>e.text)),['4','3','2'],'Retention is by entry, not by group');
console.log('Activity model tests passed');
// DOM boundary double; rendering/grouping use the production mount implementation.
class Element {
  constructor(tag) { this.tagName=tag;this.children=[];this.dataset={};this.open=false;this.scrollTop=0;this.value=''; }
  set textContent(s) { this.value=s;this.children=[]; }
  get textContent() { return this.value+this.children.map(c=>c.textContent).join(''); }
  set innerHTML(_) { throw Error('Activity must render text without HTML interpretation'); }
  appendChild(c) { this.children.push(c);return c; }
  querySelectorAll() { return this.children.filter(c=>c.tagName==='details'); }
}
global.document={createElement:tag=>new Element(tag)};
const container=new Element('div');
const view=require(modulePath).mount(container,40);
view.replace([{t:'msg',text:detailed,ts:1790859600,measurement:55}]);
assert.equal(container.children[0].open,true,'Groups begin expanded');
assert.ok(container.textContent.includes(detailed));
container.children[0].open=false;
view.append({t:'error',text:'<script>alert(1)</script>',ts:1790859601,measurement:55});
assert.equal(container.children[0].open,false,'New events preserve manual collapse');
assert.ok(container.textContent.includes('<script>alert(1)</script>'),'Text is not interpreted as markup');
view.replace([]);assert.equal(container.textContent,'No recent activity.');
console.log('Activity renderer tests passed');
