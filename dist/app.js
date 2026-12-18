// cache-busting: index.html loads app.js?v=<release>; the same tag goes on every file this page loads
const VQ=new URL(import.meta.url).search;
const {createViewer}=await import('./viewer.js'+VQ),{EN}=await import('./i18n.js'+VQ),F=await import('./form.js'+VQ);
// ---------- language ----------
let lang=(()=>{try{const q=new URLSearchParams(location.search).get('lang');if(q)return q==='en'?'en':'zh';if(/\/zh-CN\//i.test(location.pathname))return 'zh';const s=localStorage.getItem('gento-lang');if(s==='en'||s==='zh')return s}catch(e){}return /^zh/i.test(navigator.language||'zh')?'zh':'en'})();
const t=s=>lang==='en'&&EN[s]!==undefined?EN[s]:s;
const tf=(s,...a)=>t(s).replace(/\{(\d)\}/g,(_,i)=>a[i]);
const body=document.getElementById('body'),spec=document.getElementById('spec'),steps=document.getElementById('steps');
const C=await fetch('catalog.json'+VQ).then(r=>r.json());
const D=Object.fromEntries(C.dims.map((d,i)=>[d.key,i]));
const REC=['controller','power','frame'];
const prod=()=>C.products[C.dims[D.product].values.indexOf(V('product'))];
const isM=()=>prod().id==='marvin';
const vals=C.dims.map(d=>REC.includes(d.key)?d.values[1]:d.values[0]);
const V=k=>vals[D[k]],setV=(k,v)=>{vals[D[k]]=v};
const customer={国家地区:F.guessCountry(),机构法定名称:'',税号:'',联系人:'',联系电话:'',邮箱:'',街道地址:'',地址补充:'',城市:'',州省:'',邮编:'',套数:'1',其他需求:''};
const REQ=['国家地区','机构法定名称','税号','联系人','联系电话','邮箱','街道地址','城市','套数'];
let bat=0;   // spare battery packs (Luna / Skye), any number
let picked=false,step=0,ack=false,revision=1,exported=false;const ref='MV-'+crypto.randomUUID().slice(0,8).toUpperCase();
const NAMES=['机械臂','外观','末端与相机','配件','配置单'];
const SHOWN=[0,2,3,4];   // the finish step is hidden: every product has a single standard colour
const esc=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const model=()=>C.models.find(m=>m.name===V('model'));
const famOf=()=>C.families.find(f=>f.models.includes(V('model')));
const famsOf=()=>C.families.map(f=>({...f,models:f.models.filter(m=>prod().models.includes(m))})).filter(f=>f.models.length);
const color=()=>C.colors.find(c=>c.name===defColor());
const defColor=()=>prod().id==='luna'?'燕麦色':'天机白';
const off=k=>V(k)===C.dims[D[k]].values[0];
const sensorOn=()=>!off('sensor');
const locked=()=>isM()&&!off('camera')&&V('gmsl')==='GMSL2 内走线'&&!ack;
const colon=()=>lang==='en'?': ':'：';
function code(){let n=0;for(const d of C.dims){let i=d.values.indexOf(V(d.key));if(d.key==='sensorModel'&&!sensorOn())i=0;n=n*d.values.length+i}return 'MV-D2-'+String(n+1).padStart(6,'0')}
const refCode=()=>ref+'-V'+revision;
function changed(){if(exported){revision++;exported=false}}

// static page text (index.html elements carrying data-i18n)
function staticText(){
 document.documentElement.lang=lang==='en'?'en':'zh-CN';
 document.title=t('机器人配置器')+' · Gento Robotics';
 document.querySelectorAll('[data-i18n]').forEach(el=>{el.textContent=t(el.dataset.i18n)});
 document.querySelectorAll('[data-i18n-aria]').forEach(el=>el.setAttribute('aria-label',t(el.dataset.i18nAria)));
 document.querySelectorAll('[data-lang]').forEach(b=>b.setAttribute('aria-pressed',b.dataset.lang===lang));
}

// ---------- 3D ----------
let viewer=null,thumbs={};
const sides=k=>k==='gripper'?{L:!off(k),R:!off(k)}:({L:V(k)==='仅左臂'||V(k)==='左右双臂',R:V(k)==='仅右臂'||V(k)==='左右双臂'});
function state3d(){const s=sides('sensor'),m='lb63',c=color();
 return {tint:c.hex,tintMetal:c.metal,tintRough:c.rough,show:isM()?{frame:!off('frame'),base:!off('base'),ctrl:!off('controller'),psu:!off('power'),kit:step>=3}:{},ft:{L:s.L?m:null,R:s.R?m:null},cam:off('camera')?null:V('camera')==='D405GA'?'d405':'shw5g',gmsl:!isM()||off('camera')||off('gmsl')?null:V('gmsl')==='GMSL2 内走线'?'int':'ext',teleop:!isM()&&!off('teleop'),teleopGhost:!isM()&&step>=3,incl:!isM()&&step>=3,bat:isM()||prod().id==='pro'?0:bat,dock:!isM()&&!off('dock'),bay:isM()||off('bay')?0:V('bay')==='选配 2 个'?2:1,optGhost:!isM()&&step>=3,thor:/Thor/.test(V('compute')),coil:isM()&&off('camera')&&!off('coil'),coilGhost:isM()&&off('camera')&&step>=3,grip:sides('gripper')}}
let armReq=null;
let prodReq=null;
function extraThumbs(){if(!viewer||isM())return;const p=prod().id,k='tk_'+p,ki='inc_'+p+(/Thor/.test(V('compute'))?'_t':'');
 viewer.texReady().then(()=>{if(prod().id!==p)return;let ch=false;
  if(!thumbs[k]){thumbs[k]=viewer.thumb('kit',264,208,-1.1,0.75);ch=true}
  if(p!=='pro')for(const n of ['opt_dock','opt_bay','opt_bat_'+p])if(!thumbs[n]){thumbs[n]=viewer.thumb([n],264,208,-0.7,0.4);ch=true}
  if(!thumbs[ki]){thumbs[ki]=viewer.thumb('incl',264,208,-0.5,0.85);ch=true}
  if(ch&&step===3)view()})}
async function sync3d(){
 if(!viewer)return;viewer.set(state3d());
 const p=prod().id;if(prodReq!==p){prodReq=p;document.getElementById('loading').hidden=false;await viewer.setProduct(p);document.getElementById('loading').hidden=true;if(step===0)viewer.focus('all')}
 const id=model().id;if(armReq!==id){armReq=id;document.getElementById('loading').hidden=false;await viewer.setArm(id);if(armReq===id){document.getElementById('loading').hidden=true;if(step===0)viewer.focus('arms')}}
 extraThumbs();
}
const CHIPS_M=[['全景','all'],['左臂','armL'],['右臂','armR'],['末端','ee'],['支撑架','frame'],['底座','base'],['控制器','ctrl'],['电源','psu']],CHIPS_P=[['全景','all'],['左臂','armL'],['右臂','armR'],['末端','ee'],['机身','body']];
let CHIPS=CHIPS_M;
let chipOn=-1;
function chipsHTML(){const el=document.getElementById('chips');if(!el)return;const nc=isM()?CHIPS_M:CHIPS_P;if(nc!==CHIPS){CHIPS=nc;chipOn=-1}el.innerHTML=CHIPS.map(([x],k)=>'<button data-chip="'+k+'"'+(chipOn===k?' class="on"':'')+(viewer?'':' disabled')+'>'+t(x)+'</button>').join('')}
const hoverInfo=()=>Object.fromEntries(Object.entries(C.hover).map(([k,[a,d]])=>[k,{title:esc(t(a)),desc:'<span>'+esc(t(d))+'</span>'}]));
staticText();chipsHTML();
function fitInsets(){if(!viewer)return;const st=document.querySelector('.stage'),cv=document.getElementById('v3d'),ch=document.getElementById('chips'),hn=document.getElementById('hint');
 if(getComputedStyle(cv.parentElement).position!=='absolute'){viewer.setInsets({top:0,bottom:0});return}
 const r=cv.getBoundingClientRect(),H=r.height||1;viewer.setInsets({top:Math.max(0,(ch.getBoundingClientRect().bottom-r.top+12)/H),bottom:Math.max(0,(r.bottom-hn.getBoundingClientRect().top+8)/H)})}
addEventListener('resize',fitInsets);
createViewer(document.getElementById('v3d')).then(async v=>{
 viewer=v;fitInsets();viewer.setHoverInfo(hoverInfo());await sync3d();viewer.focus(step===0?'arms':'all',0);
 chipsHTML();
 const T=(k,n,y,p)=>thumbs[k]=v.thumb(n,264,208,y,p);
 T('frame',['frame'],-0.6,0.35);T('base',['base'],-0.6,0.28);T('ft_lb63',['ft_lb63'],-0.6,0.6);T('ft_kwr',['ft_kwr'],-0.6,0.6);
 T('cam_shw5g',['cam_shw5g'],-1.1,0.5);T('cam_d405',['cam_d405'],-1.1,0.5);T('grip',['grip'],-1.0,0.4);T('psu',['psu'],-0.5,0.55);T('coil',['coil'],-0.6,0.9);
 if(step===2||step===3)view();
}).catch(e=>{console.warn(e);document.getElementById('loading').remove();document.getElementById('v3d').outerHTML='<img class="fallback" src="marvin.webp" alt="'+t('Marvin 双臂产品参考图')+'">';document.getElementById('chips').remove();const h=document.getElementById('hint');h.dataset.i18n='当前浏览器不支持 WebGL2，无法显示 3D 预览，图为系列参考图。';h.textContent=t(h.dataset.i18n)});


// ---------- UI pieces ----------
const QTY={'NVIDIA Jetson Thor T5000':'灵境 Thor · Jetson Thor T5000','NVIDIA Jetson AGX Orin 64GB':'星智 003 · Jetson AGX Orin 64GB','选配 1 套':'1 套','选配 1 件':'1 件','选配 1 个':'1 个','选配 2 个':'2 个','选配 1 对':'1 对'};
const seg=(k0,labels,recJ)=>{const k=k0.split(':')[0],std=k0!==k;return '<div class="seg">'+C.dims[D[k]].values.map((v,j)=>std&&j===0?'':'<button data-k="'+k+'" data-j="'+j+'" aria-pressed="'+(V(k)===v)+'">'+esc(t(labels?labels[j]:QTY[v]||v))+(recJ===j?rec():'')+'</button>').join('')+'</div>'};
function toPanelTop(){   // new step: start reading from the top of the panel
 const p=document.querySelector('.panel');if(!p)return;const hd=(document.querySelector('header')||{}).offsetHeight||0,y=Math.max(0,p.getBoundingClientRect().top+scrollY-hd);if(scrollY>y)scrollTo({top:y,behavior:'auto'})}
const NONE_V=['不选配','无','不需要'];
function focusBtn(b){   // "View in 3D": frame the item and point at it; warn when the card's option is set to none
 const kb=b.closest('.acc')?.querySelector('.seg [data-k]'),k=kb&&kb.dataset.k;
 if((k&&D[k]!==undefined&&NONE_V.includes(C.dims[D[k]].values[0])&&off(k))||(b.dataset.focus==='bat'&&!bat)){
  if(!b.classList.contains('nosel')){const old=b.innerHTML;b.classList.add('nosel');b.textContent=t('未选择任何配件');setTimeout(()=>{b.classList.remove('nosel');b.innerHTML=old},1800)}
  return false}
 const sp=b.closest('h4')?.querySelector('span'),nm=b.dataset.label||(sp&&sp.firstChild?sp.firstChild.textContent.trim():'');
 viewer.focus(b.dataset.focus,700,nm,b.dataset.focus==='head'&&prod().id==='pro'?[t('D435 RGB-D 相机'),t('SENSING SHW5G RGB 相机 × 2')]:null);return true}
const CAM_KEY={D455C:'d455c',S56C:'s56c','LH-DS-51':'base'};
function camTable(){const g=C.camCfg;
 return '<div class="camwrap"><table class="cmp camtab"><thead><tr>'+g.cols.map(x=>'<th>'+t(x)+'</th>').join('')+'</tr></thead><tbody>'+g.rows.map(r=>{
  return '<tr><td>'+t(r[0])+'</td><td><b>'+r[2]+'</b><br><small>'+t(r[3])+'</small>'+(CAM_KEY[r[2]]?'<br><button class="mini" data-focus="cam:'+CAM_KEY[r[2]]+'" data-label="'+esc(t(r[0])+' '+r[2])+'" '+(viewer?'':'disabled')+'>'+t('在 3D 中查看')+'</button>':'')+'</td><td>'+r[4]+'</td><td>'+t(r[5])+'</td><td>'+t(r[6])+'</td></tr>'}).join('')+'</tbody></table></div>'}
function kvTable(rows){return '<table class="cmp"><tbody>'+rows.map(r=>'<tr><td>'+t(r[0])+'</td><td>'+t(r[1])+'</td></tr>').join('')+'</tbody></table>'}
function inclList(){const tp=!off('teleop'),th_=/Thor/.test(V('compute'));
 if(prod().id==='pro')return [t('交流电源线 × 1'),t('急停按钮盒 × 1')];
 return [t('GameSir 无线手柄 × 1（含充电座）'),t('485 USB-A 串口调试器 × 1'),t('调试分线束 × 1'),t('100–240 V 便携充电机 × 1（含可拆卸电源线）'),
  th_?t('工业级网线 × 2 包（Thor 计算平台）'):t('工业级网线 × 1 包'),...(th_?[t('绿联 9 口 2.5GbE 以太网交换机 × 1（Thor 计算平台）')]:[]),...(tp?[t('遥操作套件内另含工业级网线 × 1')]:[])]}
const batStep=()=>'<div class="stepper" role="group" aria-label="'+t('数量')+'"><button data-bat="-1" aria-label="'+t('减少')+'"'+(bat?'':' disabled')+'>−</button><input id="bat" type="number" inputmode="numeric" min="0" step="1" value="'+bat+'" aria-label="'+t('备用电池包')+' · '+t('数量')+'"><button data-bat="1" aria-label="'+t('增加')+'">+</button></div>'+(bat>20?'<p class="fine">'+t('3D 视图最多显示 20 个，数量以配置单为准。')+'</p>':'');
const batCard=()=>card(null,t('备用电池包'),C.notes.bat,th('opt_bat_'+prod().id,'3D 模型'),'bat','<div id="batbox">'+batStep()+'</div>').replace('<div class="acc','<div id="batcard" class="acc'+(bat?' sel':''));
function setBat(n,rerender){n=Math.max(0,Math.floor(+n||0));if(n===bat)return;changed();bat=n;if(viewer)viewer.set(state3d());const c=document.getElementById('batcard');if(c)c.classList.toggle('sel',bat>0);if(rerender){const bx=document.getElementById('batbox');if(bx)bx.innerHTML=batStep()}else{const m=document.querySelector('[data-bat="-1"]');if(m)m.disabled=!bat}}
function teleopSoftware(){   // the Apex Teleop software that comes with the VR teleoperation kit, linked to the docs
 const docs='https://docs.gentorobotics.ai/'+(lang==='en'?'':'zh-CN/')+'teleoperation/';
 return '<div class="sub"><b>'+t('随附软件：Apex Teleop')+'</b><ul class="incl">'+[
  '实时遥操作：头显显示机器人相机的第一人称画面，操作员的动作低延迟映射到机器人。',
  prod().id==='pro'?'双臂遥操作：手柄控制手臂运动和夹爪开合。':'全身遥操作：双臂、躯干与移动底盘一起控制，体感追踪器跟随操作员的腰部和腿部。',
  '数据采集：录制机器人数据与相机视频，可用 Data-Processing-Tool 转换为 LeRobot 数据集，用于训练 VLA 等模型。',
  '提供 ROS 2 接口，便于接入您自己的程序。'
 ].map(x=>'<li>'+t(x)+'</li>').join('')+'</ul><p class="fine">'+t('软件包括机器人端服务、电脑端界面和头显应用，随套件交付，版本与机器人软件匹配。')+' <a href="'+docs+'" target="_blank" rel="noopener">'+t('Apex Teleop 使用文档')+'</a></p></div>';
}
function card(k,title,note,thumb,focus,extra=''){
 const sel=k&&(k==='compute'||k.includes(':')||!off(k));
 const pic=thumb?'<div class="pic"><img src="'+thumb.src+'" alt="">'+(thumb.cap?'<em>'+t(thumb.cap)+'</em>':'')+'</div>':'';
 return '<div class="acc'+(sel?' sel':'')+(pic?'':' nopic')+'">'+pic+'<div><h4><span>'+title+'</span>'+(focus?'<button data-focus="'+focus+'" '+(viewer?'':'disabled')+'>'+t('在 3D 中查看')+'</button>':'')+'</h4><p>'+t(note)+'</p>'+(k?seg(k):'')+extra+'</div></div>';
}
const rec=()=>' <span class="rec">'+t('官方推荐')+'</span>';
const miss=k=>off(k)?'<p class="warn"><b>'+t(C.missing[k][0])+colon()+'</b>'+t(C.missing[k][1])+'</p>':'';
const missing=()=>isM()?REC.filter(off):[];
const th=(key,cap='3D 模型')=>thumbs[key]?{src:thumbs[key],cap}:null;
const help=(id,text)=>'<button class="q" data-help="'+id+'" aria-expanded="false" aria-label="'+t('说明')+'">?</button><div class="tip" id="tip-'+id+'" hidden>'+text+'</div>';
const GMSL_HELP_ZH='<b>什么是 GMSL2 相机线？</b>GMSL2（Gigabit Multimedia Serial Link 2）是一种高速串行相机链路：一根同轴线即可同时传输高清视频、控制信号和供电，前向带宽约 6 Gbps，线长可达约 15 m，常用于把腕部或头部相机接到 Jetson Orin / Thor 等主机。<br><br><b>外走线</b>：线缆沿手臂外侧固定，更换维护方便，推荐。<br><b>内走线</b>：线缆穿过关节内部，外观更整洁，但长期反复弯折可能磨损线缆，导致掉帧或信号中断，更换也更费时。';
const gmslBlock=()=>!isM()?'<div class="sub"><b>'+t('相机线走线方式')+'</b>'+seg('route',['机身内走线（标配）','外走线（可选）'])+(off('route')?'<p class="warn">'+t(C.notes.route)+'</p>':'<p class="fine">'+t(C.notes.routeExt)+'</p>')+'</div>':off('camera')?'':'<div class="sub"><b class="hq">'+t('GMSL2 相机线（随相机提供）')+help('gmsl',t(GMSL_HELP_ZH))+'</b><div class="grid">'+C.dims[D.gmsl].values.map((v,j)=>!j?'':'<button class="choice" data-k="gmsl" data-j="'+j+'" aria-pressed="'+(V('gmsl')===v)+'"><b>'+t(v)+(j===1?rec():'')+'</b><small>'+t(['无相机线需求','维护方便','需确认风险'][j])+'</small></button>').join('')+'</div>'+(V('gmsl')==='GMSL2 内走线'?'<label class="pair warn strong"><input id="ack" type="checkbox" '+(ack?'checked':'')+'><span><b>'+t('必须确认后才能继续：')+'</b>'+t('我已了解并同意，GMSL2 内走线随关节长期反复弯折，可能导致线缆磨损、偶发掉帧或信号中断，且后续更换更费时。')+'</span></label>':'')+'</div>';
function sensorTable(){const s=C.sensors;
 return '<table class="cmp spec1"><tbody>'+s.rows.map(r=>'<tr><td>'+t(r[0])+'</td><td>'+t(r[1])+'</td></tr>').join('')+'</tbody></table><p class="fine">'+t('资料：')+s.docs.map(d=>'<a href="'+d[1]+'" target="_blank" rel="noopener">'+t(d[0])+'</a>').join(' · ')+'</p>'}
const CUST_KEYS=Object.keys(customer);
// ---------- quote form: country, tax ID, phone and a structured delivery address ----------
const cc=()=>customer.国家地区;
const taxName=()=>F.taxRule(cc()).n[lang==='en'?1:0];
const taxShort=(l=lang)=>F.taxRule(cc()).n[l==='en'?1:0].replace(/\s*[（(][^）)]*[)）]\s*$/,'');
const phoneIntl=()=>F.checkPhone(cc(),customer.联系电话).intl;
const fullAddress=()=>[customer.街道地址,customer.地址补充,customer.城市,[customer.州省,customer.邮编].filter(Boolean).join(' '),F.countryName(cc(),lang)].map(x=>String(x||'').trim()).filter(Boolean).join(', ');
function custRows(){const nf=v=>v||t('未填写');
 return [['国家/地区',nf(F.countryName(cc(),lang))],['机构法定名称',nf(customer.机构法定名称)],['税号',customer.税号?taxShort()+colon()+customer.税号.trim():t('未填写')],
  ['联系人',nf(customer.联系人)],['联系电话',nf(phoneIntl())],['邮箱',nf(customer.邮箱)],['交付地址',customer.街道地址?fullAddress():t('未填写')],['套数',nf(customer.套数)]]}
// '' when the field is fine, otherwise the message to show
function fieldError(k,v){v=String(v||'').trim();
 if(!v)return REQ.includes(k)||(k==='州省'&&F.stateRequired(cc()))||(k==='邮编'&&F.postalRequired(cc()))?t('请填写此项'):'';
 if(k==='税号'){const e=F.checkTax(cc(),v);return e==='placeholder'?t('请填写真实税号，不能填写 NIL、N/A、无 等占位内容。'):e?tf('格式不符合 {0} 的规则，请检查。示例：{1}',taxName(),F.taxRule(cc()).ex||'—'):''}
 if(k==='联系电话')return F.checkPhone(cc(),v).ok?'':tf('请填写有效的电话号码（含区号）。所选国家/地区的国际区号为 {0}。',F.dialCode(cc())||'+…');
 if(k==='邮编')return F.checkPostal(cc(),v)?t('邮政编码格式不正确，请检查。'):'';
 if(k==='邮箱')return /^[^\s@]+@[^\s@]+\.[^\s@]{2,}$/.test(v)?'':t('请填写有效的邮箱地址。');
 if(k==='街道地址')return v.length<6||!/\d/.test(v)&&!/[\u4e00-\u9fff]{6,}/.test(v)?t('请填写完整的街道地址（包含门牌号），可从下拉建议中选择。'):'';
 return ''}
function quoteFields(){
 const o=F.countryOptions(lang),opt=([c,n])=>'<option value="'+c+'"'+(c===cc()?' selected':'')+'>'+esc(n)+'</option>';
 const fld=(k,label,inner,extra='')=>{const rq=REQ.includes(k)||(k==='州省'&&F.stateRequired(cc()))||(k==='邮编'&&F.postalRequired(cc()));
  return '<label class="field'+(rq?' req':'')+extra+'"><span>'+label+(rq?' <span class="star" aria-hidden="true">*</span>':'')+'</span>'+inner+'<small class="err" data-err="'+k+'"></small></label>'};
 const inp=(k,type='text',attrs='')=>{const rq=REQ.includes(k)||(k==='州省'&&F.stateRequired(cc()))||(k==='邮编'&&F.postalRequired(cc()));return '<input data-c="'+k+'" type="'+type+'" value="'+esc(customer[k])+'"'+(rq?' required aria-required="true"':'')+attrs+'>'};
 const tr=F.taxRule(cc());
 return fld('国家地区',t('国家/地区'),'<select data-c="国家地区" required aria-required="true"><option value="">'+t('请选择')+'</option><optgroup label="'+t('常用')+'">'+o.top.map(opt).join('')+'</optgroup><optgroup label="'+t('全部')+'">'+o.rest.map(opt).join('')+'</optgroup></select>')+
  fld('机构法定名称',t('机构法定名称'),inp('机构法定名称','text',' autocomplete="organization" placeholder="'+t('输入名称可从登记库建议中选择，也可直接填写')+'"')+'<small class="hint">'+t('请填写营业执照或注册文件上的完整法定名称。初创或注册中的公司，可直接填写拟注册名称，例如 “XX Robotics, S.L. (en constitución)”。')+'</small>')+
  fld('税号',t('税号')+(cc()?' · '+esc(taxName()):''),inp('税号','text',' placeholder="'+esc(tr.ex||'')+'" autocomplete="off" spellcheck="false"'),'')+
  (cc()?'':'<p class="fine">'+t('请先选择国家/地区，税号与电话会按该地区的格式检查。')+'</p>')+
  fld('联系人',t('联系人'),inp('联系人','text',' autocomplete="name"'))+
  fld('联系电话',t('联系电话'),'<span class="tel"><b class="dial">'+esc(F.dialCode(cc())||'+')+'</b>'+inp('联系电话','tel',' autocomplete="tel-national" placeholder="'+t('含区号，例如 650 555 0100')+'"')+'</span>')+
  fld('邮箱',t('邮箱'),inp('邮箱','email',' autocomplete="email"'))+
  '<fieldset class="addr"><legend>'+t('交付地址')+'</legend>'+
  fld('街道地址',t('街道地址（含门牌号）'),inp('街道地址','text',' autocomplete="address-line1" placeholder="'+t('输入地址后可从建议中选择')+'"'))+
  fld('地址补充',t('楼层、单元、收货部门（可选）'),inp('地址补充','text',' autocomplete="address-line2"'))+
  '<div class="addr3">'+fld('城市',t('城市'),inp('城市','text',' autocomplete="address-level2"'))+fld('州省',t('州 / 省'),inp('州省','text',' autocomplete="address-level1"'))+fld('邮编',t('邮政编码'),inp('邮编','text',' autocomplete="postal-code"'))+'</div></fieldset>'+
  fld('套数',t('套数'),inp('套数','number',' min="1" step="1"'))+
  fld('其他需求',t('其他需求'),'<textarea data-c="其他需求" rows="3">'+esc(customer.其他需求)+'</textarea>')}
function wireQuote(){const s=document.querySelector('[data-c="街道地址"]');if(!s)return;
 const o=document.querySelector('[data-c="机构法定名称"]');if(o)F.attachOrgSuggest(o,cc,n=>{changed();customer.机构法定名称=n.name;o.value=n.name;if(!cc()&&n.cc){customer.国家地区=n.cc;renderQuote()}summaryView();document.querySelector('[data-c="税号"]')?.focus()},lang==='en'?'en':'zh');

 F.attachAddressSuggest(s,cc,a=>{changed();if(a.cc&&a.cc!==cc()){customer.国家地区=a.cc}customer.街道地址=a.line1;customer.城市=a.city;customer.州省=a.state;customer.邮编=a.postal;renderQuote();summaryView();document.querySelector('[data-c="地址补充"]')?.focus()},lang==='en'?'en':'zh');
 F.loadPhoneLib().then(()=>{const d=document.querySelector('.tel .dial');if(d)d.textContent=F.dialCode(cc())||'+'}).catch(()=>{})}
function renderQuote(){const q=document.getElementById('qfields');if(!q)return;q.innerHTML=quoteFields();wireQuote()}
function showErr(x){const k=x.dataset.c,m=fieldError(k,x.value),e=document.querySelector('[data-err="'+k+'"]');x.setCustomValidity(m);x.closest('.field')?.classList.toggle('bad',!!m);if(e)e.textContent=m;return m}

// rows: [label (zh key, translated on display), value (already in the current language)]
const computeName=()=>/Thor/.test(V('compute'))?t('灵境 Thor（灵境智源 N1100，NVIDIA Jetson Thor T5000，1 TB NVMe SSD，128 GB 内存）'):t('星智 003（NVIDIA Jetson AGX Orin 64GB，1 TB NVMe SSD，64 GB 内存）');
function rows(){
 const m=model(),s=sides('sensor'),n=(s.L&&s.R)?2:1;
 const r=[['参考编号',refCode()],['日期',new Date().toLocaleDateString(lang==='en'?'en-US':'zh-CN')],...custRows(),
  ['产品',t(prod().name)+' · '+t(prod().sub)],['机械臂型号',tf('左右臂均为 {0}',m.name)+' · '+[m.reach,m.payload,m.weight].join(' / ')],
  ['相机线',off('camera')?(isM()&&!off('coil')?t('GMSL2 相机线 × 1 对（2 根，盘卷交付）'):t('不需要')):!isM()?(off('route')?t('机身内走线（标配）'):t('外走线（客户选择）')):tf('GMSL2 相机线，{0}（随相机提供）',t(V('gmsl').replace('GMSL2 ','')))],...(isM()&&!off('camera')&&V('gmsl')==='GMSL2 内走线'?[['内走线风险',t(ack?'客户已确认线缆弯折、信号与维护风险':'待确认')]]:[]),
  ['腕部相机套件',off('camera')?t('不选配'):tf('{0}（左右臂各 1 套）',V('camera'))],...(!off('camera')&&isM()?[['相机接入提示',t('需自备 GMSL2 解串板读取视频流（Marvin 双臂不含 Orin 与解串板）')]]:[]),
  ['末端六维力传感器',sensorOn()?V('sensorModel')+' · '+t(V('sensor'))+tf('（{0} 个）',n):t('不选配')],
  ['KernelMind Omni-Gripper',off('gripper')?t('不选配'):t('左右双臂各 1 个（共 2 个）')],
  ...(isM()?[]:[[prod().id==='pro'?'头部相机':'整机相机',t(C.headCams[prod().id].summary)],['计算平台',computeName()+t('（集成于机身）')],...(prod().id!=='pro'?[...['thorax','dock','bay'].map(k=>[C.dims[D[k]].label,off(k)?t('不选配'):t(V(k)==='选配 2 个'?'2 个':'1 个')]),['电池包',bat?tf('标配 1 个/台 + 备用 {0} 个（整单）',bat):t('标配 1 个/台（无备用）')]]:[]),['VR 遥操作套件',off('teleop')?t('不选配'):prod().id==='pro'?t('KernelMind Apex 遥操作套件 × 1（含 Meta Quest 3）'):t('KernelMind Apex 遥操作套件 × 1（含 PICO 4 Ultra 与体感追踪器）')],['标配附件',inclList().join('；')]]),
  ...(isM()?['controller','power','frame','base']:[]).map(k=>[C.dims[D[k]].label,(lang==='en'?({'选配 1 套':'1 set','选配 1 件':'1 unit'}[V(k)]||t(V(k))):V(k))+(k==='controller'&&!off(k)?t('（预装控制 SDK 固件，含以太网线）'):'')]),
  ...(off('base')||!isM()?[]:[['海外交付提示',t('移动底座体积大、重量重，中国大陆以外交付运费可能大幅增加；可考虑含底座及一体化控制箱的 Marvin Pro')]]),
  ...missing().map(k=>['未选配提示',t(C.dims[D[k]].label)+colon()+t(C.missing[k][2])]),
  ['其他需求',customer.其他需求||t('无')],...(customer.其他需求?[['定制状态',t('待研发评估')]]:[])];
 return r;
}
function pickView(){const pk=document.getElementById('pick');
 pk.innerHTML='<h1>'+t('选择产品')+'</h1><p>'+t('先选择要配置的产品，下一步再选择机械臂与配件。')+'</p><div class="pgrid">'+C.products.map((p,j)=>'<button class="pcard" data-prod="'+j+'"><div class="im"><img src="'+p.img+'" alt="'+esc(t(p.name))+'" loading="lazy"></div><div class="tx"><b>'+t(p.name)+'</b><small>'+t(p.short)+'</small><small>'+t(p.key)+'</small><span class="go">'+t('开始配置')+' →</span></div></button>').join('')+'</div>'}
function view(){
 const pk=document.getElementById('pick'),mn=document.querySelector('main');
 if(!picked){pk.hidden=false;mn.hidden=true;pickView();return}
 if(mn.hidden){pk.hidden=true;mn.hidden=false;setTimeout(()=>{dispatchEvent(new Event('resize'));viewer&&viewer.focus(isM()?'arms':'all',0)},30)}
 sync3d();
 const m=model(),names=NAMES.map(t),P=prod();
 {const st=document.querySelector('.stage');st.querySelector('.eyebrow').textContent=P.id==='luna'?'GENTO LUNA':P.id==='skye'?'GENTO SKYE':P.id==='pro'?'MARVIN PRO':'MARVIN SERIES';st.querySelector('h1').textContent=P.name.replace(' 双臂','');const p=st.querySelector('h1+p');p.dataset.i18n=P.id==='marvin'?'双臂力控机械臂':P.sub;p.textContent=t(p.dataset.i18n);}
 spec.innerHTML=[[m.reach,'工作半径'],[m.payload,'额定负载'],[m.weight,'单臂重量']].map(([v,l])=>'<div><strong>'+v+'</strong><small>'+t(l)+'</small></div>').join('');
 steps.innerHTML='<button class="prodbtn" data-pick="1" title="'+t('更换产品')+'">'+({marvin:'Marvin',pro:'Marvin Pro',luna:'Luna',skye:'Skye'}[P.id])+' ⇄</button>'+SHOWN.map((i,k)=>'<button class="'+(step===i?'on':'')+'" data-step="'+i+'"'+(i>2&&locked()?' disabled title="'+t('请先确认内走线风险')+'"':'')+'><i>'+(k+1)+'</i>'+names[i]+'</button>').join('');
 let h='<h2>'+t(['选择机械臂','外观颜色',isM()?'末端执行与腕部相机':'末端执行与相机','选择配件','预览配置单'][step])+'</h2>';
 if(step===0){const fam=famsOf().find(f=>f.id===famOf().id)||famsOf()[0],P=prod();
  if(!isM())h+='<div class="sub"><b>'+tf('{0} 整机参数',P.name)+'</b><table class="cmp spec1"><tbody>'+C.productSpecs[P.id].map(r=>'<tr><td>'+t(r[0])+'</td><td>'+t(r[1])+'</td></tr>').join('')+'</tbody></table></div>';
  h+='<p class="quiet">'+t('先选择系列，再选择臂长。双臂系统左右臂为同一型号。')+'</p><h3>'+t('手臂系列')+'</h3><div class="grid">'+famsOf().map(f=>'<button class="choice fam" data-fam="'+f.id+'" aria-pressed="'+(fam.id===f.id)+'"><b>'+t(f.name)+(f.tag?' <span class="rec">'+t(f.tag)+'</span>':'')+'</b><ul>'+f.points.map(p=>'<li>'+t(p)+'</li>').join('')+'</ul><small>'+t(f.use)+'</small></button>').join('')+'</div>';
  h+='<h3>'+tf('臂长（{0}）',t(fam.name))+'</h3><div class="grid g3">'+fam.models.map(nm=>{const x=C.models.find(q=>q.name===nm),j=C.models.indexOf(x);return '<button class="choice" data-k="model" data-j="'+j+'" aria-pressed="'+(V('model')===nm)+'"><b>'+x.reach+(/615|696/.test(nm)?rec():'')+'</b><small>'+nm+'<br>'+tf('负载 {0} · 单臂 {1}',x.payload,x.weight)+'</small></button>'}).join('')+'</div>';}
 if(step===1){
  {const cc=C.colors.find(x=>x.name===defColor());
  h+='<h3>'+t('壳体颜色')+'</h3><div class="grid"><button class="choice" data-k="color" data-j="'+C.dims[D.color].values.indexOf(cc.name)+'" aria-pressed="true"><b><i class="swatch" style="background:'+cc.swatch+'"></i>'+t(cc.name)+'</b><small>'+t('标准色')+'</small></button></div>';
  h+='<p class="quiet">'+t(prod().id==='luna'?'Gento Luna 统一为燕麦色亮光外壳。':prod().id==='skye'?'Gento Skye 为白色机身配蓝色头部。':'壳体统一为天机白亮光表面，双臂共用颜色。')+'</p>';}
 }
 if(step===2){
  h+='<p class="quiet">'+t('末端配件会实时显示在 3D 视图中，未选的夹爪以浅色轮廓显示。安装顺序为法兰 → 力传感器 → 相机支架 → 夹爪。')+'</p>';
  const camKey=V('camera')==='D405GA'?'cam_d405':'cam_shw5g';
  const P=prod(),cd0=C.cameras[V('camera')],mo=(P.id==='luna'||P.id==='skye')&&cd0&&C.camerasMob[V('camera')],cd=mo?{...cd0,rows:cd0.rows.map(r=>[r[0],mo[r[0]]||r[1]])}:cd0;
  if(P.id==='luna'||P.id==='skye'){h+=card(null,t(C.camCfg.title),C.camCfg.note,null,'head',camTable());h+=card('thorax',t('胸部 RGB-D 相机'),C.notes.thorax,null,'cam:chest','<table class="cmp spec1"><tbody>'+C.thoraxSpec.map(r=>'<tr><td>'+t(r[0])+'</td><td>'+t(r[1])+'</td></tr>').join('')+'</tbody></table>')}
  else if(!isM()){const hc=C.headCams[P.id];h+=card(null,t(hc.title),'',null,'head','<table class="cmp spec1"><tbody>'+hc.rows.map(r=>'<tr><td>'+t(r[0])+'</td><td>'+t(r[1])+'</td></tr>').join('')+'</tbody></table>'+(hc.link?'<p class="fine"><a href="'+hc.link[1]+'" target="_blank" rel="noopener">'+t(hc.link[0])+'</a></p>':''));}
  h+=card(isM()?'camera':'camera:std',t(isM()?'腕部相机套件（双臂）':'腕部相机套件（双臂，标配）'),isM()?C.notes.camera:C.notes[P.id+'Camera'],th(camKey),'ee:cam',cd?'<div class="sub"><b>'+t(cd.name)+'</b><table class="cmp spec1"><tbody>'+cd.rows.map(r=>'<tr><td>'+t(r[0])+'</td><td>'+t(r[1])+'</td></tr>').join('')+'</tbody></table><p class="fine">'+t(cd.note)+' <a href="'+cd.link[1]+'" target="_blank" rel="noopener">'+t(cd.link[0])+'</a></p>'+(!off('camera')&&isM()?'<p class="warn">'+t(C.gmslDecoder)+'</p>':'')+'</div>'+gmslBlock():'');
  const ftKey='ft_lb63';
  h+=card('sensor',t('末端六维力传感器'),C.notes.sensor,th(ftKey,'3D 示意'),'ee:ft',sensorOn()?'<div class="sub"><b>'+t('型号')+'</b>LinkTouch LB63-6-200-15-1.2<p class="fine">'+t('LinkTouch 与 Blue-Dot 为同一家公司，现货供应。')+'</p>'+sensorTable()+'</div>':'');
  h+=card('gripper',t('KernelMind Omni-Gripper 夹爪（双臂）'),C.notes.gripper,th('grip'),'ee:grip',off('gripper')?'':'<p class="note8">'+t(C.pinOrient)+'</p>');
 }
 if(step===3&&!isM()){const P=prod(),ci=C.dims[D.compute].values.indexOf(V('compute'));
  h+='<p class="note8">'+t(C.notes[P.id+'Integrated'])+'</p>';
  h+=card('compute',t('计算平台'),C.notes.compute[P.id],null,'compute','<table class="cmp"><thead><tr><th>'+t('规格')+'</th>'+C.compute.cols.map((x,i)=>'<th'+(i===ci?' class="on"':'')+'>'+t(x)+'</th>').join('')+'</tr></thead><tbody>'+C.compute.rows.map(r=>'<tr><td>'+t(r[0])+'</td><td'+(ci===0?' class="on"':'')+'>'+t(r[1])+'</td><td'+(ci===1?' class="on"':'')+'>'+t(r[2])+'</td></tr>').join('')+'</tbody></table><p class="fine">'+t(C.compute.foot)+' '+t('资料：')+C.compute.docs.map(d=>'<a href="'+d[1]+'" target="_blank" rel="noopener">'+d[0]+'</a>').join(' · ')+'</p>');
  {h+=card(null,t('标配附件（与机器人一同交付）'),P.id==='pro'?C.notes.inclPro:C.notes.incl,th('inc_'+P.id+(/Thor/.test(V('compute'))?'_t':''),'3D 模型'),'incl','<ul class="incl">'+inclList().map(x=>'<li>'+x+'</li>').join('')+'</ul>');}
  h+=card('teleop',t('VR 遥操作套件')+' <span class="rec">KernelMind Apex</span>',P.id==='pro'?C.notes.teleop:C.notes.teleopMob,th('tk_'+P.id,'3D 模型'),'teleop',teleopSoftware()+'<p class="fine">'+t('在 3D 视图中将鼠标移到套件上可打开盒盖，点击可取出套件内容。')+'</p>');
  if(P.id!=='pro'){h+=card('dock',t('智能移动充电桩'),C.notes.dock,th('opt_dock','3D 模型'),'dock',off('dock')?'':kvTable(C.dockSpecs));
   h+=card('bay',t('独立电池充电仓'),C.notes.bay,th('opt_bay','3D 模型'),'bay',off('bay')?'':'<p class="fine"><b>'+t('输入特性')+'</b></p>'+kvTable(C.baySpecs.in)+'<p class="fine"><b>'+t('输出特性')+'</b></p>'+kvTable(C.baySpecs.out));
   h+=batCard();
  }
 }
 if(step===3&&isM()){
  h+='<p class="quiet">'+t('选中的配件会实时出现在 3D 视图中，未选配件以浅色轮廓显示。')+'</p>';
  h+=card('controller',t('控制器模块')+rec(),C.notes.controller,{src:'acc-controller.jpg',cap:'实物图'},'ctrl',miss('controller'));
  h+=card('power',t('电源模块')+rec(),C.notes.power,th('psu')||{src:'acc-power.jpg',cap:'实物图'},'psu',miss('power'));
  h+=card('frame',t('机器人支撑架')+rec(),C.notes.frame,th('frame'),'frame',miss('frame'));
  if(off('camera'))h+=card('coil',t('GMSL2 相机线'),C.notes.coil,th('coil'),'coil');
  h+=card('base',t('机器人底座'),C.notes.base,th('base'),'base',off('base')?'':'<p class="warn"><b>'+t(C.baseShip[0])+colon()+'</b>'+t(C.baseShip[1])+'<br>'+t(C.baseShip[2])+'</p>');
 }
 if(step===4)h+=(viewer?'<h3>'+t('配置效果图')+'</h3><img class="shot" id="shot" alt="'+t('当前配置的 3D 效果图')+'">':'')+(missing().length?'<div class="warn"><b>'+t('以下官方推荐配件未选配：')+'</b><ul class="misslist">'+missing().map(k=>'<li><b>'+t(C.dims[D[k]].label)+'</b>'+colon()+t(C.missing[k][1])+'</li>').join('')+'</ul><button data-step="3">'+t('返回配件选择')+'</button></div>':'')+'<details open id="quote"><summary>'+t('询价信息')+'</summary><p class="fine">'+t('带 * 的为必填项。')+'</p><div id="qfields">'+quoteFields()+'</div>'+'</details><h3>'+t('配置明细')+'</h3><div id="summary"></div>';
 const nx=step===0?2:step+1,pv=step===2?0:step-1;const next=step<4?'<button class="next" data-step="'+nx+'"'+(step===2&&locked()?' disabled':'')+'>'+t('下一步')+' · '+names[nx]+'</button>':'<button class="next" id="pdf">'+t('下载配置单 PDF')+'</button><button id="mail">'+t('通过邮件询价')+'</button>';
 body.innerHTML=h+'<div class="actions">'+(step?'<button data-step="'+pv+'">'+t('上一步')+'</button>':'<button data-pick="1">'+t('上一步')+'</button>')+next+'</div>'+(step===2&&locked()?'<p class="block">'+t('请先勾选上方的内走线风险确认，才能继续下一步。')+'</p>':'')+(step===4?'<p class="quiet">'+t('邮件询价会打开邮件草稿。请附上下载的 PDF 和定制资料，再发送给 Gento。')+' '+t('邮箱')+colon()+'<a href="mailto:sales@gentorobotics.ai">sales@gentorobotics.ai</a></p>':'');
 if(step===4){summaryView();wireQuote();if(viewer)setTimeout(()=>{const s=document.getElementById('shot');if(s)s.src=viewer.snapshot(1200,800)},400)}
}
function summaryView(){document.getElementById('summary').innerHTML=rows().map(([k,v])=>'<div class="line"><span>'+t(k)+'</span><b>'+esc(v)+'</b></div>').join('')}
function valid(){if(locked()){step=2;view();document.getElementById('ack').focus();return false}
 const fs=[...document.querySelectorAll('[data-c]')];let first=null;
 for(const x of fs){const m=showErr(x);if(m&&!first)first=x}
 if(first){const d=document.getElementById('quote');if(d)d.open=true;first.scrollIntoView({block:'center'});first.focus({preventScroll:true});first.reportValidity();return false}
 return true}
function setLang(l){if(l===lang)return;lang=l;try{localStorage.setItem('gento-lang',l)}catch(e){}staticText();chipsHTML();if(viewer)viewer.setHoverInfo(hoverInfo());view()}
const FOCUS_OF={teleop:'teleop',dock:'dock',bay:'bay',compute:'compute',coil:'coil',gmsl:'cable',camera:'ee',sensor:'ee',sensorModel:'ee',gripper:'ee',controller:'ctrl',power:'psu',frame:'frame',base:'base'};
document.addEventListener('click',e=>{
 const lb=e.target.closest('[data-lang]');if(lb){setLang(lb.dataset.lang);return}
 const hb=e.target.closest('[data-help]');if(hb){const x=document.getElementById('tip-'+hb.dataset.help);x.hidden=!x.hidden;hb.setAttribute('aria-expanded',!x.hidden);return}
 if(e.target.closest('#home')){e.preventDefault();picked=false;view();scrollTo(0,0);return}
 const b=e.target.closest('button');if(!b||b.disabled)return;
 if(b.dataset.bat){const was=bat;setBat(bat+ +b.dataset.bat,true);if(viewer&&bat&&bat!==was)viewer.focus('bat',500,t('备用电池包'));document.querySelector('[data-bat="'+b.dataset.bat+'"]:not([disabled])')?.focus();return}
 if(b.dataset.chip!==undefined){chipOn=+b.dataset.chip;viewer&&viewer.focus(CHIPS[chipOn][1]);document.querySelectorAll('[data-chip]').forEach(x=>x.classList.toggle('on',x===b));return}
 if(b.dataset.focus){if(viewer){if(!focusBtn(b))return;const v=document.getElementById('view'),r=v.getBoundingClientRect(),hd=(document.querySelector('header')||{}).offsetHeight||0;if(r.top<hd||r.bottom>innerHeight)scrollTo({top:scrollY+r.top-hd-8,behavior:'smooth'})}return}
 if(b.dataset.step!==undefined){let s=+b.dataset.step;if(s===1)s=2;if(s>2&&locked()){step=2;view();return}step=s;view();toPanelTop();if(viewer&&step===4)viewer.focus('all');if(viewer&&step===0)viewer.focus('arms');if(viewer&&step===3)viewer.focus('all');return}
 if(b.dataset.pick){picked=false;view();scrollTo(0,0);return}
 if(b.dataset.prod!==undefined){const P=C.products[+b.dataset.prod];if(P.id!==prod().id){changed();setV('product',C.dims[D.product].values[+b.dataset.prod]);if(!P.models.includes(V('model')))setV('model',P.models[0]);if(!isM()&&V('camera')!=='SHW5G'&&V('camera')!=='D405GA')setV('camera','SHW5G');if(!isM()){setV('gmsl','不需要');ack=false}else if(!off('camera')&&off('gmsl'))setV('gmsl','GMSL2 外走线');if(!isM()||!off('camera'))setV('coil','不选配');if(P.id==='luna')setV('color','燕麦色');else if(P.id==='pro'||P.id==='skye'||V('color')==='燕麦色')setV('color','天机白');chipsHTML();}picked=true;step=0;view();scrollTo(0,0);return}
 if(b.dataset.fam){const f=C.families.find(x=>x.id===b.dataset.fam);if(!f.models.includes(V('model'))){changed();setV('model',f.models[0]);}view();if(viewer)setTimeout(()=>viewer.focus('arms'),400);return}
 if(b.dataset.k){changed();const k=b.dataset.k;setV(k,C.dims[D[k]].values[+b.dataset.j]);if(k==='gmsl')ack=false;if(k==='camera'){if(!off('camera')&&isM()){if(off('gmsl'))setV('gmsl','GMSL2 外走线')}else{setV('gmsl','不需要');ack=false}if(!off('camera'))setV('coil','不选配')}view();
  const kk=k==='sensorModel'?'sensor':k,fb=document.querySelector('.acc .seg [data-k="'+kk+'"]')?.closest('.acc')?.querySelector('[data-focus]'),f=FOCUS_OF[k];
  if(viewer&&!off(kk)){if(fb)setTimeout(()=>focusBtn(fb),60);else if(f)setTimeout(()=>viewer.focus(f),60)}if(k==='model'&&viewer)setTimeout(()=>viewer.focus('arms'),400);return}
 if(b.id==='pdf'&&valid()){sendQuote('pdf');downloadPdf()}
 else if(b.id==='mail'&&valid()){sendQuote('email');downloadPdf().then(()=>{location.href='mailto:sales@gentorobotics.ai?subject='+encodeURIComponent(t('Marvin 配置询价')+' '+refCode())+'&body='+encodeURIComponent(rows().map(([k,v])=>t(k)+(lang==='en'?': ':'　')+v).join('\n'))})}
});
document.addEventListener('input',e=>{const x=e.target;if(x.dataset&&x.dataset.c!==undefined&&x.closest('.field.bad')){x.setCustomValidity('');if(x.checkValidity()&&(!x.required||x.value.trim()))x.closest('.field').classList.remove('bad')}});
document.addEventListener('input',e=>{if(e.target.id==='bat'&&e.target.value!=='')setBat(e.target.value,false)});
document.addEventListener('keydown',e=>{if(e.target.id==='bat'&&e.key==='Enter')e.target.blur()});
document.addEventListener('change',e=>{const x=e.target;if(x.id==='bat'){setBat(x.value,true);const bx=document.getElementById('batbox');if(bx&&x.value!==String(bat)){bx.innerHTML=batStep()}if(viewer&&bat)viewer.focus('bat',500,t('备用电池包'));return}if(x.id==='ack'){changed();ack=x.checked;view()}});
document.addEventListener('input',e=>{const x=e.target;if(x.dataset.c){changed();customer[x.dataset.c]=x.value;if(x.closest('.field.bad'))showErr(x);summaryView()}});
document.addEventListener('focusout',e=>{const x=e.target;if(!x.dataset||!x.dataset.c||!x.closest('#qfields'))return;
 if(x.dataset.c==='联系电话'&&x.value.trim()){const p=F.checkPhone(cc(),x.value);if(p.ok&&p.shown){x.value=p.shown;customer.联系电话=p.shown;summaryView()}}
 if(x.value.trim())showErr(x)});
document.addEventListener('change',e=>{if(e.target.dataset&&e.target.dataset.c==='国家地区'){customer.国家地区=e.target.value;renderQuote();summaryView();document.querySelector('[data-c="国家地区"]')?.focus()}});
// quote sheet: after the required fields are filled, each PDF save or email sends the configuration to the
// Google Apps Script web app in C.quoteEndpoint, which makes (or updates) a quote tab named after the reference code
function quoteData(action){
 const L=lang;lang='en';let list;try{list=rows().map(([k,v])=>[t(k),String(v)])}finally{lang=L}
 const s=sides('sensor'),P=prod();
 return {ref:refCode(),action,lang:L,sentAt:new Date().toISOString(),page:location.href.split('#')[0],
  customer:{organization:customer.机构法定名称,country:F.countryName(cc(),'en'),countryCode:cc(),taxIdType:taxShort('en'),taxId:customer.税号.trim(),contact:customer.联系人,phone:phoneIntl(),email:customer.邮箱,address:(()=>{const L=lang;lang='en';try{return fullAddress()}finally{lang=L}})(),addressParts:{line1:customer.街道地址,line2:customer.地址补充,city:customer.城市,state:customer.州省,postal:customer.邮编},sets:Math.max(1,parseInt(customer['套数'],10)||1),notes:customer['其他需求']},
  config:{product:P.id,model:V('model'),compute:isM()?'':(/Thor/.test(V('compute'))?'thor':'orin'),camera:off('camera')?'':V('camera'),
   cameraRouting:isM()?(off('gmsl')?'':V('gmsl')==='GMSL2 内走线'?'internal':'external'):(off('route')?'internal':'external'),gmslCablePair:isM()&&!off('coil'),
   forceSensors:sensorOn()?(s.L?1:0)+(s.R?1:0):0,forceSensorModel:sensorOn()?V('sensorModel'):'',grippers:off('gripper')?0:2,
   teleop:!isM()&&!off('teleop'),chestCamera:!isM()&&P.id!=='pro'&&!off('thorax'),dock:!isM()&&P.id!=='pro'&&!off('dock'),
   chargingStations:!isM()&&P.id!=='pro'?(off('bay')?0:V('bay')==='选配 2 个'?2:1):0,batteries:!isM()&&P.id!=='pro'?bat:0,
   controller:isM()&&!off('controller'),power:isM()&&!off('power'),frame:isM()&&!off('frame'),base:isM()&&!off('base')},
  summary:list}}
function sendQuote(action){const u=C.quoteEndpoint;if(!u)return;
 try{fetch(u,{method:'POST',mode:'no-cors',keepalive:true,body:JSON.stringify(quoteData(action))}).catch(e=>console.warn('quote sheet',e))}catch(e){console.warn('quote sheet',e)}}
const PDF_FONT=getComputedStyle(document.body).fontFamily||'sans-serif';
// save a generated file: inside a claude.ai artifact use its downloads capability, elsewhere a normal browser download
async function saveFile(name,blob){
 if(window.claude&&typeof window.claude.use==='function'){try{const dl=await window.claude.use('downloads');if(dl){await dl.save({filename:name,data:blob});return}}catch(e){if(e&&e.code==='declined')return;console.warn(e)}}
 const a=document.createElement('a');a.href=URL.createObjectURL(blob);a.download=name;document.body.appendChild(a);a.click();a.remove();setTimeout(()=>URL.revokeObjectURL(a.href),20000);
}
async function downloadPdf(){
 let shot=null;if(viewer){shot=new Image();shot.src=viewer.snapshot(1120,700);await shot.decode().catch(()=>{shot=null})}
 const pages=[];let c,ctx,y;
 function page(){c=document.createElement('canvas');c.width=1240;c.height=1754;ctx=c.getContext('2d');ctx.fillStyle='white';ctx.fillRect(0,0,c.width,c.height);ctx.fillStyle='#0B0A0A';ctx.font='600 40px '+PDF_FONT;ctx.fillText('Gento Robotics  /  '+t('Marvin 配置单'),60,90);ctx.fillStyle='#00C896';ctx.fillRect(60,108,64,4);y=165;pages.push(c)}
 page();
 if(shot){ctx.drawImage(shot,60,125,1120,700);ctx.fillStyle='#5E6461';ctx.font='20px '+PDF_FONT;ctx.fillText(t('3D 效果图（颜色与材质为示意，以实物为准）'),60,855);y=915}
 for(const [k0,v] of rows()){const k=t(k0);if(y>1570)page();let fs=23;ctx.font='600 '+fs+'px '+PDF_FONT;while(ctx.measureText(k).width>295&&fs>15){fs--;ctx.font='600 '+fs+'px '+PDF_FONT}ctx.fillStyle='#5E6461';ctx.fillText(k,60,y);ctx.font='24px '+PDF_FONT;let line='';const toks=(String(v).match(/[\u2e80-\u9fff\u3000-\u303f\uff00-\uffef]|[^\s\u2e80-\u9fff\u3000-\u303f\uff00-\uffef]+\s*|\s+/g)||[]).concat(['\n']);for(const tk of toks){if(tk==='\n'||(line&&ctx.measureText(line+tk).width>800)){ctx.fillStyle='#0B0A0A';ctx.font='24px '+PDF_FONT;ctx.fillText(line.trimEnd(),375,y);y+=36;if(y>1630)page();ctx.font='24px '+PDF_FONT;line=''}if(tk!=='\n')line+=(line?tk:tk.trimStart())}ctx.fillStyle='#e4e6e5';ctx.fillRect(60,y-19,1120,1);y+=19}
 const enc=new TextEncoder(),chunks=[],offs=[0];let len=0;function add(s){let a=typeof s==='string'?enc.encode(s):s;chunks.push(a);len+=a.length}function obj(n,s){offs[n]=len;add(n+' 0 obj\n'+s)}add('%PDF-1.4\n');obj(1,'<< /Type /Catalog /Pages 2 0 R >>\nendobj\n');obj(2,'<< /Type /Pages /Count '+pages.length+' /Kids ['+pages.map((_,i)=>(3+i*3)+' 0 R').join(' ')+'] >>\nendobj\n');
 pages.forEach((cv,i)=>{let n=3+i*3;obj(n,'<< /Type /Page /Parent 2 0 R /MediaBox [0 0 595 842] /Resources << /XObject << /Art '+(n+1)+' 0 R >> >> /Contents '+(n+2)+' 0 R >>\nendobj\n');let bytes=Uint8Array.from(atob(cv.toDataURL('image/jpeg',.94).split(',')[1]),v=>v.charCodeAt(0));obj(n+1,'<< /Type /XObject /Subtype /Image /Width 1240 /Height 1754 /ColorSpace /DeviceRGB /BitsPerComponent 8 /Filter /DCTDecode /Length '+bytes.length+' >>\nstream\n');add(bytes);add('\nendstream\nendobj\n');let draw='q 595 0 0 842 0 0 cm /Art Do Q\n';obj(n+2,'<< /Length '+draw.length+' >>\nstream\n'+draw+'endstream\nendobj\n')});let start=len;add('xref\n0 '+offs.length+'\n0000000000 65535 f \n'+offs.slice(1).map(n=>String(n).padStart(10,'0')+' 00000 n \n').join('')+'trailer\n<< /Size '+offs.length+' /Root 1 0 R >>\nstartxref\n'+start+'\n%%EOF');await saveFile(ref+'-V'+revision+'.pdf',new Blob(chunks,{type:'application/pdf'}));exported=true
}
view();
