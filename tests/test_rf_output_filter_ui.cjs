/* Offline DOM-contract/interaction tests; mocked HTTP only, no live DDS. */
'use strict';
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const script = fs.readFileSync(path.join(__dirname, '../dds_swarm_fusion/static/rf-output-filter.js'), 'utf8');
const defaults = {enabled:true,block_unmatched:true,min_position_updates:3,min_hits:2,
 angle_gate_deg:6.5,time_tolerance_ms:1200,history_s:12,max_position_gap_s:4,offline_s:5,
 azimuth_convention:'east_ccw',azimuth_offset_deg:0,time_offset_ms:0,min_model_confidence:.5,
 drone_models_by_device:{'4001':['Dji_Air3_L']}};
const clone = x => JSON.parse(JSON.stringify(x));
const drain = async () => { for(let i=0;i<10;i++) await new Promise(resolve=>setImmediate(resolve)); };

function harness(settings=defaults) {
  const elements = new Map();
  class Element {
    constructor(tag) { this.tag=tag; this.attrs={}; this.events={}; this.children=[]; this.value='';
      this.checked=false; this.disabled=false; this.textContent=''; this.open=false;
      this.classList={toggle(){}}; }
    set id(value) {this.attrs.id=value; elements.set(value,this);}
    get id() {return this.attrs.id;}
    set value(value) {this._value=String(value);}
    get value() {return this._value;}
    setAttribute(k,v) {this.attrs[k]=String(v);}
    getAttribute(k) {return this.attrs[k]??null;}
    set innerHTML(value) {
      this.html=value;
      for(const [,tag,attrs] of value.matchAll(/<([a-z]+)\b([^>]*\bid="[^"]+"[^>]*)>/g)) {
        const e=new Element(tag);
        for(const [,key,v] of attrs.matchAll(/([\w-]+)="([^"]*)"/g)) e.setAttribute(key,v);
        e.id=e.attrs.id; e.disabled=/\sdisabled(?:\s|$)/.test(attrs);
        if(tag==='select')e.value='all';
      }
    }
    addEventListener(name,fn) {this.events[name]=fn;}
    append(...items) {this.children.push(...items);}
    replaceChildren(...items) {this.children=items;}
    checkValidity(){return true;}
    showModal() {this.open=true;}
    close() {this.open=false;}
    async click() {if(!this.disabled)this.events.click?.();await drain();}
  }
  const state={instance_id:'fixture',revision:0,saved_hash:'hash0',settings:clone(settings),
    saved_settings:clone(settings),config_path:'/fixture/output_filter.yaml',config_error:null,
    filter_window_policy:'track_initial',filter_window_s:9,unsaved:false,decisions:[],batch:null};
  const h={state,requests:[],online:true,mode:'ok',poll:null,queued:null};
  const response=()=>({alive:true,available:true,state:clone(state),token:'test-token'});
  const ack=(command,ok=true)=>{
    if(ok){state.settings=clone(command.settings);state.revision++;
      if(command.save){state.saved_settings=clone(command.settings);state.saved_hash='hash'+state.revision;}}
    state.unsaved=JSON.stringify(state.settings)!==JSON.stringify(state.saved_settings);
    state.last_command={request_id:'request-'+h.requests.length,ok,saved:ok&&command.save,error:ok?null:'permission denied'};
  };
  const fetch=async(url,options={})=>{
    if(!h.online)throw Error('offline');
    if(options.method!=='POST')return {ok:true,json:async()=>response()};
    const command=JSON.parse(options.body);h.requests.push(command);
    if(h.mode==='pending'){h.queued=command;return {ok:true,json:async()=>({...response(),pending:true,request_id:'request-'+h.requests.length})};}
    ack(command,h.mode!=='fail');
    return {ok:h.mode!=='fail',json:async()=>({...response(),result:clone(state.last_command)})};
  };
  h.ack=()=>{ack(h.queued);h.queued=null;};
  const document={body:new Element('body'),createElement:tag=>new Element(tag),getElementById:id=>elements.get(id)};
  const context={document,window:{},fetch,AbortSignal:{timeout:()=>null},setInterval:fn=>{h.poll=fn;},confirm:()=>true};
  vm.runInNewContext(script,context);
  h.el=id=>document.getElementById('rf-'+id);
  h.checked=flag=>h.el(flag).getAttribute('aria-checked')==='true';
  h.refresh=async()=>{h.poll();await drain();};
  h.open=()=>h.el('open').click();
  return h;
}


(async()=>{
  const h=harness();
  assert.equal(h.el('enabled').disabled,true);await h.open();
  assert.equal(h.el('enabled').checked,true);
  assert.equal(h.el('block_unmatched').checked,true);
  assert.equal(h.el('rid_position_enabled').disabled,true,'legacy reader has no RID policy');
  const rid=harness({...defaults,rid_position_enabled:true,rid_position_gate_m:75,
    provisional_eo_large_sources:['eo_1112']});
  await rid.open();
  assert.equal(rid.el('rid_position_enabled').checked,true);
  assert.match(rid.el('rid-policy').textContent,/eo_1112/);
  rid.state.batch={usable_rf_targets:3,usable_rid_positions:2,position_conflicts:1,
    confirmed:1,class_changed:1,blocked:0};
  await rid.refresh();
  assert.match(rid.el('counts').textContent,/RID 位置 2/);
  assert.match(rid.el('counts').textContent,/连续位置冲突 1/);
  rid.el('rid_position_gate_m').value='0';
  rid.el('rid_position_gate_m').events.input();
  await rid.el('save').click();
  assert.equal(rid.requests.length,0);
  rid.el('rid_position_gate_m').value='65';
  await rid.el('apply').click();
  assert.equal(rid.state.settings.rid_position_gate_m,65);
  assert.equal(rid.state.saved_settings.rid_position_gate_m,75);
  rid.el('rid_position_enabled').checked=false;
  rid.el('rid_position_enabled').events.input();
  rid.el('rid_position_enabled').events.change();
  assert.equal(rid.el('rid_position_gate_m').disabled,true);
  await rid.el('save').click();
  assert.equal(rid.state.saved_settings.rid_position_enabled,false);
  assert.deepEqual(rid.state.saved_settings.provisional_eo_large_sources,['eo_1112']);
  h.el('block_unmatched').checked=false;h.el('block_unmatched').events.input();
  assert.equal(h.requests.length,0,'a toggle must not send before apply');
  await h.refresh();assert.equal(h.el('block_unmatched').checked,false,'poll preserves draft');
  await h.el('apply').click();
  assert.equal(h.requests[0].save,false);assert.equal(h.state.settings.block_unmatched,false);
  assert.equal(h.state.saved_settings.block_unmatched,true);
  await h.el('save').click();
  assert.equal(h.state.saved_settings.block_unmatched,false);
  const reopened=harness(h.state.saved_settings);await reopened.open();
  assert.equal(reopened.el('block_unmatched').checked,false,'saved opt-out survives reopening');
  reopened.el('block_unmatched').checked=true;reopened.el('block_unmatched').events.input();
  await reopened.el('save').click();
  assert.equal(reopened.state.saved_settings.block_unmatched,true);
  assert.deepEqual(h.requests[1].settings.drone_models_by_device,defaults.drone_models_by_device);
  assert.match(h.el('message').textContent,/已保存并应用/);
  h.online=false;await h.refresh();assert.equal(h.el('save').disabled,true);
  const p=harness();await p.open();
  p.el('enabled').checked=false;p.el('enabled').events.input();
  p.mode='pending';await p.el('save').click();
  assert.equal(p.el('enabled').disabled,true);p.ack();await p.refresh();
  assert.equal(p.el('enabled').checked,false);assert.equal(p.state.saved_settings.enabled,false);
  const stale=harness();await stale.open();
  stale.el('block_unmatched').checked=false;stale.el('block_unmatched').events.input();
  stale.state.revision++;await stale.refresh();await stale.el('save').click();
  assert.equal(stale.requests.length,0);assert.match(stale.el('message').textContent,/已被修改/);
  const fail=harness();await fail.open();
  fail.el('block_unmatched').checked=false;fail.el('block_unmatched').events.input();
  fail.mode='fail';await fail.el('save').click();
  assert.equal(fail.state.settings.block_unmatched,true);
  assert.match(fail.el('message').textContent,/permission denied/);
  console.log('RF output panel: defaults, toggle/apply/save, allowlist preservation, ACK, offline, CAS and write-error tests passed');
})().catch(e=>{console.error(e);process.exitCode=1;});
