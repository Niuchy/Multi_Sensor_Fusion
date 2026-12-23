/* Independent output policy; no canvas manipulation and no protocol writes. */
(() => {
  'use strict';
  const numbers = [
    ['min_position_updates','最少有效定位点数',3,20,1], ['min_hits','最少独立命中数',2,10,1],
    ['angle_gate_deg','辅助方位门限 °',.1,30,.1], ['time_tolerance_ms','最近点时间容差 ms',0,3000,100],
    ['history_s','滚动证据窗口 s',3,60,1], ['max_position_gap_s','最大位置插值间隔 s',.1,10,.1],
    ['offline_s','无新证据旁路时间 s',.5,30,.5], ['azimuth_offset_deg','设备方位补偿 °',-180,180,.1],
    ['time_offset_ms','设备时间补偿 ms',-10000,10000,100], ['min_model_confidence','型号最低置信度',.01,1,.05],
  ];
  const states={disabled:'辅助关闭',exempt_known_or_nonradar:'非雷达未知目标，免检',
    bypass_no_usable_rf:'射频无有效数据/站址未知，旁路',pending_positions:'等待足够定位点',
    pending_rf:'等待独立射频命中',ambiguous:'关联有歧义',confirmed:'射频辅助已确认',
    position_conflict:'已关联 RID 连续位置冲突'};
  let latest=null,baseline=null,dirty=false,busy=false,pending=null,loading=false;
  const open=document.createElement('button');open.id='rf-open';open.textContent='射频辅助 / 未命中过滤';
  const dialog=document.createElement('dialog');dialog.id='rf-dialog';
  dialog.innerHTML=`<header><h2>射频辅助输出判定</h2><button id="rf-close">关闭</button></header>
    <p>辅助雷达未知类别。启用位置复核后，允许核验指定光电单独报告的“大型目标”。单源测向跟踪器仍使用 2.5° 门限。</p>
    <div id="rf-message" role="status">正在读取融合节点…</div><div id="rf-runtime"></div>
    <label class="rf-switch"><input type="checkbox" role="switch" id="rf-enabled"> 开启射频辅助判定及未知类别优化</label>
    <label class="rf-switch"><input type="checkbox" role="switch" id="rf-block_unmatched"> 未确认时拦截正式 DDS（射频静默目标可能漏报，内部航迹仍保留）</label>
    <label class="rf-switch"><input type="checkbox" role="switch" id="rf-rid_position_enabled"> 用 RID 目标位置复核关联，缺少坐标时沿用测向判定</label>
    <label>RID 水平位置门限（米）<input type="number" id="rf-rid_position_gate_m" min="5" max="500" step="1"></label>
    <p id="rf-rid-policy"></p>
    <p>两次命中须同一射频目标、不同报文时刻，并对应不同定位时刻。0°占位、遥控端、重复/过期报文不计；多目标方位歧义不作确认。无有效射频或站址未知时旁路。</p>
    <div class="rf-grid">${numbers.map(([key,label,min,max,step])=>`<label>${label}<input id="rf-${key}" type="number" min="${min}" max="${max}" step="${step}"></label>`).join('')}
    <label>旧量测原始方位约定<select id="rf-azimuth_convention"><option value="east_ccw">东零、逆时针</option><option value="north_cw">北零、顺时针</option></select></label></div>
    <p>实装频侦在输入层按 equipment.yaml 转为 ENU（东零逆时针）。本页方位约定只用于无转换标记的旧量测；已转换的数据直接用于判定，不会再次旋转。角度补偿只影响本页输出判定，不修改跟踪器。</p>
    <p>方位/时间偏置必须经现场校准。当前输入的型号白名单与设备分类开关来自 configs/rf_devices.yaml（启动读取）；输出阈值保存在 configs/rf_output_filter.yaml。未知/遥控端/截断型号不修正类别。旧内核射频分类只作为证据，不能绕过本面板开关及3点/2次命中。修改参数后重新积累证据。</p>
    <p id="rf-edit"></p><div class="rf-actions"><button id="rf-apply">应用到当前运行</button><button id="rf-save">保存配置并应用</button><button id="rf-restore">载入已保存值</button><button id="rf-refresh">刷新生效值</button></div>
    <p id="rf-counts">等待输出批次</p><p>最终 DDS 是否放行请看 F 编号旁标注。射频按滚动窗口持续判定。点数不足的滑行保护由“DDS 输出过滤”单独设置。</p>
    <div class="rf-table"><table><thead><tr><th>航迹</th><th>射频判定</th><th>定位点 / 命中</th><th>型号与分类</th><th>方位差 °</th><th>关联 RID 位置差 m</th></tr></thead><tbody id="rf-rows"></tbody></table></div>`;
  document.body.append(open,dialog);
  const el=id=>document.getElementById('rf-'+id);
  const inputs=['enabled','block_unmatched','azimuth_convention','rid_position_enabled','rid_position_gate_m',...numbers.map(r=>r[0])];
  function say(message,warn=false){el('message').textContent=message;el('message').classList.toggle('rf-warn',warn);}
  function buttons(){
    const ready=latest?.alive&&latest?.available, locked=!ready||busy||!!pending;
    for(const id of inputs)el(id).disabled=locked;
    const supportsRid=typeof latest?.state?.settings?.rid_position_enabled==='boolean';
    el('rid_position_enabled').disabled=locked||!supportsRid;
    el('rid_position_gate_m').disabled=locked||!supportsRid||!el('rid_position_enabled').checked;
    for(const id of ['apply','save'])el(id).disabled=locked;
    el('save').disabled=locked||!!latest?.state?.config_error;
    el('restore').disabled=!latest?.state?.saved_settings||busy||!!pending;
    el('refresh').disabled=busy||!!pending;
  }
  function fill(s){
    for(const key of ['enabled','block_unmatched'])el(key).checked=s[key];
    for(const [key]of numbers)el(key).value=s[key];
    el('azimuth_convention').value=s.azimuth_convention;
    el('rid_position_enabled').checked=!!s.rid_position_enabled;
    el('rid_position_gate_m').value=s.rid_position_gate_m??'';
  }
  function remember(){baseline={instance_id:latest.state.instance_id,expected_revision:latest.state.revision,expected_saved_hash:latest.state.saved_hash};}
  function render(data){
    latest=data;const s=data.state;
    if(s){
      if(!dirty&&!pending){fill(s.settings);remember();}
      el('runtime').textContent=`${data.alive?'节点在线':'节点离线，旧状态不可操作'}｜辅助 ${s.settings.enabled?'开':'关'}｜未命中拦截 ${s.settings.block_unmatched?'开':'关'}｜版本 ${s.revision}\n配置：${s.config_path}\n${s.unsaved?'当前有未保存参数':'运行参数与已保存值一致'}${s.config_error?'；配置读取异常：'+s.config_error:''}`;
      const b=s.batch;
      el('rid-policy').textContent=typeof s.settings.rid_position_enabled==='boolean'
        ?'位置复核'+(s.settings.rid_position_enabled?'开启':'关闭')+'，光电复核范围 '+((s.settings.provisional_eo_large_sources||[]).join('、')||'无')+'。零评分仅接受设备配置明确登记的 RID 型号，仍须独立命中。'
        :'当前融合节点尚未支持 RID 位置复核。';
      el('counts').textContent=b?`可用射频目标 ${b.usable_rf_targets}，其中含 RID 位置 ${b.usable_rid_positions??'—'}；连续位置冲突 ${b.position_conflicts??'—'}；辅助确认 ${b.confirmed}；类别补充 ${b.class_changed}；本规则拦截 ${b.blocked}（最多列100条）`:'等待新输出批次';
      el('rows').replaceChildren();
      for(const r of s.decisions||[]){
        const tr=document.createElement('tr');
        const source=(r.original_cls==='large_target'?'大型目标复核 · ':'')+(r.rf_model||'—')+(r.unscored?'（无评分）':'');
        for(const text of [`F${r.id}`,`${states[r.state]||r.state}${r.blocked?' / DDS拦截':''}`,`${r.points} / ${r.hits}`,source+(r.class_changed?' → 无人机':''),Number.isFinite(r.residual_deg)?r.residual_deg.toFixed(2):'—',Number.isFinite(r.rid_separation_m)?r.rid_separation_m.toFixed(1):'—']){
          const td=document.createElement('td');td.textContent=text;tr.append(td);
        }
        el('rows').append(tr);
      }
    }
    if(pending){
      const ack=s?.last_command;
      if(ack?.request_id===pending.id){
        pending=null;
        if(ack.ok){dirty=false;fill(s.settings);remember();say(ack.saved?'融合节点已确认：配置已保存并应用。':'融合节点已确认：临时参数已应用。');}
        else say('未生效：'+ack.error,true);
      }else if(Date.now()>pending.deadline){pending=null;say('未收到匹配确认。结果未知，请刷新生效值后核对，勿假定保存成功。',true);}
    }
    if(!data.alive||!data.available)say('融合节点未连接或未加载新模块；当前不可应用/保存。',true);
    buttons();
  }
  async function poll(){
    if(loading||busy)return;loading=true;
    try{const response=await fetch('/api/rf-output-filter',{cache:'no-store'});if(!response.ok)throw new Error('HTTP '+response.status);render(await response.json());}
    catch(error){if(latest)latest.alive=false;say('读取失败：'+error.message,true);buttons();}finally{loading=false;}
  }
  async function apply(save){
    if(busy||pending||!latest?.alive||!latest?.available||!baseline)return;
    const state=latest.state;
    if(baseline.instance_id!==state.instance_id||baseline.expected_revision!==state.revision||(save&&baseline.expected_saved_hash!==state.saved_hash)){
      say('运行参数或配置已被修改，请“刷新生效值”后重新编辑。',true);return;
    }
    const settings=JSON.parse(JSON.stringify(state.settings));
    settings.enabled=el('enabled').checked;settings.block_unmatched=el('block_unmatched').checked;
    settings.azimuth_convention=el('azimuth_convention').value;
    if(typeof settings.rid_position_enabled==='boolean'){
      settings.rid_position_enabled=el('rid_position_enabled').checked;
      const gate=Number(el('rid_position_gate_m').value);
      if(!Number.isFinite(gate)||gate<5||gate>500){say('RID 水平位置门限应在 5 到 500 米之间',true);return;}
      settings.rid_position_gate_m=gate;
    }
    for(const [key]of numbers){if(el(key).value.trim()===''||!el(key).checkValidity()){say('请检查数值：'+key,true);return;}settings[key]=Number(el(key).value);}
    busy=true;buttons();
    try{
      const response=await fetch('/api/rf-output-filter/apply',{method:'POST',headers:{'Content-Type':'application/json','x-output-filter-token':latest.token},body:JSON.stringify({...baseline,settings,save})});
      const data=await response.json();
      if(!response.ok)throw new Error(data.result?.error||data.detail||'HTTP '+response.status);
      if(data.pending){pending={id:data.request_id,deadline:Date.now()+10000};say('请求已发送，等待融合节点确认…');}
      else if(data.result?.ok){dirty=false;say(data.result.saved?'融合节点已确认：配置已保存并应用。':'融合节点已确认：临时参数已应用。');}
      else throw new Error('未收到有效确认');
      render(data);
    }catch(error){say('未确认生效：'+error.message,true);}finally{busy=false;buttons();}
  }
  for(const key of inputs)el(key).addEventListener('input',()=>{dirty=true;el('edit').textContent='有未应用修改；按钮变化不会立即影响DDS，请应用或保存。';});
  el('rid_position_enabled').addEventListener('change',buttons);
  open.addEventListener('click',()=>{dialog.showModal();poll();});
  el('close').addEventListener('click',()=>dialog.close());
  el('apply').addEventListener('click',()=>apply(false));el('save').addEventListener('click',()=>apply(true));
  el('restore').addEventListener('click',()=>{if(latest?.state?.saved_settings){fill(latest.state.saved_settings);remember();dirty=true;el('edit').textContent='已载入保存值；尚未应用。';}});
  el('refresh').addEventListener('click',()=>{dirty=false;el('edit').textContent='';poll();});
  buttons();setInterval(()=>{if(dialog.open||pending)poll();},1000);
})();
