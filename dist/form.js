// Quote form helpers: country list, tax ID rules per country, phone numbers (libphonenumber-js),
// postal codes and OpenStreetMap address suggestions (Photon).
const VQ = new URL(import.meta.url).search;

// ISO 3166-1 alpha-2 codes. Names come from the browser (Intl.DisplayNames) in the page language.
const ISO = ('AD AE AF AG AI AL AM AO AR AS AT AU AW AX AZ BA BB BD BE BF BG BH BI BJ BL BM BN BO BQ BR BS BT BW BY BZ CA CC CD CF CG CH CI CK CL CM CN CO CR CU CV CW CX CY CZ ' +
  'DE DJ DK DM DO DZ EC EE EG EH ER ES ET FI FJ FK FM FO FR GA GB GD GE GF GG GH GI GL GM GN GP GQ GR GT GU GW GY HK HN HR HT HU ID IE IL IM IN IO IQ IR IS IT JE JM JO JP ' +
  'KE KG KH KI KM KN KP KR KW KY KZ LA LB LC LI LK LR LS LT LU LV LY MA MC MD ME MF MG MH MK ML MM MN MO MP MQ MR MS MT MU MV MW MX MY MZ NA NC NE NF NG NI NL NO NP NR NU NZ ' +
  'OM PA PE PF PG PH PK PL PM PN PR PS PT PW PY QA RE RO RS RU RW SA SB SC SD SE SG SH SI SJ SK SL SM SN SO SR SS ST SV SX SY SZ TC TD TG TH TJ TK TL TM TN TO TR TT TV TW TZ ' +
  'UA UG UM US UY UZ VA VC VE VG VI VN VU WF WS XK YE YT ZA ZM ZW').split(' ');
const TOP = ['US', 'CN', 'CA', 'GB', 'DE', 'FR', 'ES', 'IT', 'NL', 'CH', 'JP', 'KR', 'SG', 'HK', 'TW', 'AU', 'IN', 'AE'];

export function countryName(code, lang) {
  if (!code) return '';
  try { return new Intl.DisplayNames([lang === 'en' ? 'en' : 'zh-CN'], { type: 'region' }).of(code) || code; } catch (e) { return code; }
}
export function countryOptions(lang) {
  const coll = new Intl.Collator(lang === 'en' ? 'en' : 'zh-CN');
  const rest = ISO.filter(c => !TOP.includes(c)).map(c => [c, countryName(c, lang)]).sort((a, b) => coll.compare(a[1], b[1]));
  return { top: TOP.map(c => [c, countryName(c, lang)]), rest };
}
export function guessCountry() {
  for (const l of navigator.languages || [navigator.language || '']) { const m = /-([A-Z]{2})\b/i.exec(l); if (m && ISO.includes(m[1].toUpperCase())) return m[1].toUpperCase(); }
  return '';
}

// ---------- tax IDs ----------
const clean = v => String(v || '').toUpperCase().replace(/[\s.\-\/]/g, '');
const PLACEHOLDER = /^(NIL|NULL|NONE|NA|N\/?A|NO|NOTAPPLICABLE|TBD|TBC|UNKNOWN|无|没有|暂无|待定|0+|X+|-+)$/i;
function luhn(s) { let sum = 0; for (let i = 0; i < s.length; i++) { let d = +s[s.length - 1 - i]; if (i % 2) { d *= 2; if (d > 9) d -= 9; } sum += d; } return sum % 10 === 0; }
function uscc(s) {   // 统一社会信用代码 (GB 32100-2015)
  const cs = '0123456789ABCDEFGHJKLMNPQRTUWXY', w = [1, 3, 9, 27, 19, 26, 16, 17, 20, 29, 25, 13, 8, 24, 10, 30, 28];
  if (!/^[0-9A-HJ-NPQRTUWXY]{18}$/.test(s)) return false;
  let sum = 0; for (let i = 0; i < 17; i++) sum += cs.indexOf(s[i]) * w[i];
  return cs[(31 - sum % 31) % 31] === s[17];
}
function esNif(s) {  // DNI, NIE and CIF (company)
  s = s.replace(/^ES/, ''); const L = 'TRWAGMYFPDXBNJZSQVHLCKE';
  if (/^\d{8}[A-Z]$/.test(s)) return L[+s.slice(0, 8) % 23] === s[8];
  if (/^[XYZ]\d{7}[A-Z]$/.test(s)) return L[+('XYZ'.indexOf(s[0]) + s.slice(1, 8)) % 23] === s[8];
  if (/^[KLM]\d{7}[A-Z]$/.test(s)) return true;
  if (/^[ABCDEFGHJNPQRSUVW]\d{7}[0-9A-J]$/.test(s)) {
    const d = s.slice(1, 8).split('').map(Number); let sum = d[1] + d[3] + d[5];
    for (const k of [0, 2, 4, 6]) { const x = d[k] * 2; sum += Math.floor(x / 10) + x % 10; }
    const c = (10 - sum % 10) % 10; return s[8] === String(c) || s[8] === 'JABCDEFGHI'[c];
  }
  return false;
}
function abn(s) { if (!/^\d{11}$/.test(s)) return false; const w = [10, 1, 3, 5, 7, 9, 11, 13, 15, 17, 19]; let sum = 0; for (let i = 0; i < 11; i++) sum += (+s[i] - (i ? 0 : 1)) * w[i]; return sum % 89 === 0; }
function cnpj(s) {
  if (!/^\d{14}$/.test(s) || /^(\d)\1{13}$/.test(s)) return false;
  const dv = n => { const w = n === 12 ? [5, 4, 3, 2, 9, 8, 7, 6, 5, 4, 3, 2] : [6, 5, 4, 3, 2, 9, 8, 7, 6, 5, 4, 3, 2]; let sum = 0; for (let i = 0; i < n; i++) sum += +s[i] * w[i]; const r = sum % 11; return r < 2 ? 0 : 11 - r; };
  return dv(12) === +s[12] && dv(13) === +s[13];
}
const vat = (cc, body) => new RegExp('^(' + cc + ')?(' + body + ')$');
// n: [zh, en] name of the ID; ex: example shown as placeholder; re: format on the cleaned value; ck: extra checksum
export const TAX = {
  US: { n: ['EIN（雇主识别号，9 位）', 'EIN (Employer Identification Number, 9 digits)'], ex: '12-3456789', re: /^\d{9}$/ },
  CA: { n: ['BN（商业号码，9 位）', 'BN (Business Number, 9 digits)'], ex: '123456782', re: /^\d{9}(RT\d{4}|RC\d{4})?$/, ck: s => luhn(s.slice(0, 9)) },
  CN: { n: ['统一社会信用代码（18 位）', 'Unified Social Credit Code (18 characters)'], ex: '91310000MA1FL0000N', re: /^[0-9A-Z]{18}$/, ck: uscc },
  ES: { n: ['NIF / CIF（如 B12345674）', 'NIF / CIF (e.g. B12345674)'], ex: 'B12345674', re: /^(ES)?[0-9A-Z]\d{7}[0-9A-Z]$/, ck: esNif },
  GB: { n: ['VAT 号或公司注册号（CRN）', 'VAT number or Company Registration Number (CRN)'], ex: 'GB123456789', re: /^(GB)?(\d{9}|\d{12})$|^([A-Z]{2}\d{6}|\d{8})$/ },
  DE: { n: ['USt-IdNr.（增值税号）或 Steuernummer', 'USt-IdNr. (VAT ID) or Steuernummer'], ex: 'DE123456789', re: /^(DE)?\d{9}$|^\d{10,13}$/ },
  FR: { n: ['TVA 号（增值税号）或 SIREN / SIRET', 'TVA (VAT number) or SIREN / SIRET'], ex: 'FR12345678901', re: /^(FR)?[0-9A-Z]{2}\d{9}$|^\d{9}$|^\d{14}$/, ck: s => !/^\d{9}$|^\d{14}$/.test(s) || luhn(s) },
  IT: { n: ['Partita IVA（11 位）', 'Partita IVA (11 digits)'], ex: 'IT12345678901', re: vat('IT', '\\d{11}') },
  NL: { n: ['BTW-id（增值税号）或 KvK 号', 'BTW-id (VAT number) or KvK number'], ex: 'NL123456789B01', re: /^(NL)?\d{9}B\d{2}$|^\d{8}$/ },
  BE: { n: ['增值税号 / 企业号（10 位）', 'VAT / enterprise number (10 digits)'], ex: 'BE0123456789', re: vat('BE', '[01]\\d{9}') },
  AT: { n: ['UID（ATU + 8 位）', 'UID (ATU + 8 digits)'], ex: 'ATU12345678', re: /^(AT)?U\d{8}$/ },
  CH: { n: ['UID（CHE + 9 位）', 'UID (CHE + 9 digits)'], ex: 'CHE-123.456.789', re: /^(CHE)?\d{9}(MWST|TVA|IVA)?$/ },
  SE: { n: ['增值税号 / 组织号', 'VAT / organisation number'], ex: 'SE556677889901', re: vat('SE', '\\d{10}(01)?') },
  DK: { n: ['CVR / 增值税号（8 位）', 'CVR / VAT number (8 digits)'], ex: 'DK12345678', re: vat('DK', '\\d{8}') },
  FI: { n: ['Y-tunnus / 增值税号（8 位）', 'Business ID / VAT number (8 digits)'], ex: 'FI12345678', re: vat('FI', '\\d{8}') },
  NO: { n: ['组织号（9 位）', 'Organisation number (9 digits)'], ex: 'NO123456789MVA', re: /^(NO)?\d{9}(MVA)?$/ },
  PL: { n: ['NIP（10 位）', 'NIP (10 digits)'], ex: 'PL1234567890', re: vat('PL', '\\d{10}') },
  PT: { n: ['NIF / NIPC（9 位）', 'NIF / NIPC (9 digits)'], ex: 'PT123456789', re: vat('PT', '\\d{9}') },
  IE: { n: ['增值税号 / 税号', 'VAT / tax reference number'], ex: 'IE1234567T', re: /^(IE)?(\d{7}[A-W][A-IW]?|\d[A-Z+*]\d{5}[A-W])$/ },
  GR: { n: ['ΑΦΜ / 增值税号（9 位）', 'AFM / VAT number (9 digits)'], ex: 'EL123456789', re: /^(EL|GR)?\d{9}$/ },
  CZ: { n: ['DIČ / 增值税号', 'DIČ / VAT number'], ex: 'CZ12345678', re: vat('CZ', '\\d{8,10}') },
  SK: { n: ['IČ DPH（10 位）', 'IČ DPH (10 digits)'], ex: 'SK1234567890', re: vat('SK', '\\d{10}') },
  HU: { n: ['增值税号（8 位）', 'VAT number (8 digits)'], ex: 'HU12345678', re: /^(HU)?\d{8}(\d{3})?$/ },
  RO: { n: ['CUI / 增值税号', 'CUI / VAT number'], ex: 'RO12345678', re: vat('RO', '\\d{2,10}') },
  BG: { n: ['增值税号（9–10 位）', 'VAT number (9–10 digits)'], ex: 'BG123456789', re: vat('BG', '\\d{9,10}') },
  HR: { n: ['OIB（11 位）', 'OIB (11 digits)'], ex: 'HR12345678901', re: vat('HR', '\\d{11}') },
  SI: { n: ['增值税号（8 位）', 'VAT number (8 digits)'], ex: 'SI12345678', re: vat('SI', '\\d{8}') },
  LT: { n: ['增值税号', 'VAT number'], ex: 'LT123456789', re: vat('LT', '\\d{9}|\\d{12}') },
  LV: { n: ['增值税号（11 位）', 'VAT number (11 digits)'], ex: 'LV12345678901', re: vat('LV', '\\d{11}') },
  EE: { n: ['增值税号（9 位）', 'VAT number (9 digits)'], ex: 'EE123456789', re: vat('EE', '\\d{9}') },
  LU: { n: ['增值税号（8 位）', 'VAT number (8 digits)'], ex: 'LU12345678', re: vat('LU', '\\d{8}') },
  CY: { n: ['增值税号', 'VAT number'], ex: 'CY12345678X', re: vat('CY', '\\d{8}[A-Z]') },
  MT: { n: ['增值税号（8 位）', 'VAT number (8 digits)'], ex: 'MT12345678', re: vat('MT', '\\d{8}') },
  JP: { n: ['法人番号（13 位）', 'Corporate Number (13 digits)'], ex: '1234567890123', re: /^(T)?\d{13}$/ },
  KR: { n: ['사업자등록번호（10 位）', 'Business Registration Number (10 digits)'], ex: '123-45-67890', re: /^\d{10}$/ },
  TW: { n: ['統一編號（8 位）', 'Business Administration Number (8 digits)'], ex: '12345678', re: /^\d{8}$/ },
  HK: { n: ['商业登记号码（BR，8 位）', 'Business Registration number (BR, 8 digits)'], ex: '12345678', re: /^\d{8}(\d{3}\d{2}\d{2}|\d{3})?$/ },
  MO: { n: ['纳税人编号', 'Taxpayer number'], ex: '12345678', re: /^\d{6,10}$/ },
  SG: { n: ['UEN', 'UEN'], ex: '201912345K', re: /^(\d{8}[A-Z]|\d{9}[A-Z]|[TSR]\d{2}[A-Z]{2}\d{4}[A-Z])$/ },
  AU: { n: ['ABN（11 位）', 'ABN (11 digits)'], ex: '51 824 753 556', re: /^\d{11}$/, ck: abn },
  NZ: { n: ['NZBN（13 位）或 IRD 号', 'NZBN (13 digits) or IRD number'], ex: '9429041234567', re: /^\d{13}$|^\d{8,9}$/ },
  IN: { n: ['GSTIN（15 位）或 PAN（10 位）', 'GSTIN (15 characters) or PAN (10 characters)'], ex: '27AAPFU0939F1ZV', re: /^\d{2}[A-Z]{5}\d{4}[A-Z][1-9A-Z]Z[0-9A-Z]$|^[A-Z]{5}\d{4}[A-Z]$/ },
  MX: { n: ['RFC', 'RFC'], ex: 'ABC123456T12', re: /^[A-ZÑ&]{3,4}\d{6}[A-Z0-9]{3}$/ },
  BR: { n: ['CNPJ（14 位）', 'CNPJ (14 digits)'], ex: '11.222.333/0001-81', re: /^\d{14}$/, ck: cnpj },
  IL: { n: ['公司号 / 增值税号（9 位）', 'Company / VAT number (9 digits)'], ex: '512345678', re: /^\d{9}$/ },
  AE: { n: ['TRN（15 位）', 'TRN (15 digits)'], ex: '100123456700003', re: /^\d{15}$/ },
  SA: { n: ['增值税号（15 位）', 'VAT number (15 digits)'], ex: '300123456700003', re: /^3\d{13}3$/ },
  TR: { n: ['VKN（10 位）', 'VKN (10 digits)'], ex: '1234567890', re: /^\d{10,11}$/ },
  RU: { n: ['ИНН（10 或 12 位）', 'INN (10 or 12 digits)'], ex: '7701234567', re: /^\d{10}$|^\d{12}$/ },
  TH: { n: ['税号（13 位）', 'Tax ID (13 digits)'], ex: '0105555123456', re: /^\d{13}$/ },
  VN: { n: ['MST（10 或 13 位）', 'MST (10 or 13 digits)'], ex: '0101234567', re: /^\d{10}(\d{3})?$/ },
  ID: { n: ['NPWP（15–16 位）', 'NPWP (15–16 digits)'], ex: '01.234.567.8-912.000', re: /^\d{15,16}$/ },
  PH: { n: ['TIN（9–12 位）', 'TIN (9–12 digits)'], ex: '123-456-789-000', re: /^\d{9}(\d{3})?$/ },
  MY: { n: ['税号 / SST 号', 'Tax / SST number'], ex: 'C1234567890', re: /^[A-Z0-9]{8,16}$/ },
  ZA: { n: ['增值税号（10 位）', 'VAT number (10 digits)'], ex: '4123456789', re: /^4\d{9}$/ },
};
const TAX_DEFAULT = { n: ['税号 / 企业注册号', 'Tax ID / company registration number'], ex: '', re: /^[A-Z0-9]{4,20}$/ };
export const taxRule = cc => TAX[cc] || TAX_DEFAULT;
// '' when valid, otherwise a message key: 'placeholder' | 'format'
export function checkTax(cc, v) {
  const raw = String(v || '').trim(), s = clean(raw);
  if (!raw) return '';
  if (PLACEHOLDER.test(raw.replace(/\s/g, '')) || PLACEHOLDER.test(s)) return 'placeholder';
  const r = taxRule(cc);
  if (!r.re.test(s) || (r.ck && !r.ck(s))) return 'format';
  return '';
}

// ---------- postal codes ----------
const POST = {
  US: /^\d{5}(-\d{4})?$/, CA: /^[A-Z]\d[A-Z] ?\d[A-Z]\d$/, GB: /^[A-Z]{1,2}\d[A-Z\d]? ?\d[A-Z]{2}$/, CN: /^\d{6}$/, IN: /^\d{6}$/, SG: /^\d{6}$/, RU: /^\d{6}$/, VN: /^\d{6}$/,
  DE: /^\d{5}$/, ES: /^\d{5}$/, FR: /^\d{5}$/, IT: /^\d{5}$/, FI: /^\d{5}$/, MX: /^\d{5}$/, MY: /^\d{5}$/, TH: /^\d{5}$/, KR: /^\d{5}$/, TR: /^\d{5}$/, SA: /^\d{5}(-\d{4})?$/, ID: /^\d{5}$/,
  JP: /^\d{3}-?\d{4}$/, AU: /^\d{4}$/, CH: /^\d{4}$/, AT: /^\d{4}$/, BE: /^\d{4}$/, DK: /^\d{4}$/, NO: /^\d{4}$/, NZ: /^\d{4}$/, PH: /^\d{4}$/, ZA: /^\d{4}$/, HU: /^\d{4}$/, BG: /^\d{4}$/, LU: /^\d{4}$/,
  NL: /^\d{4} ?[A-Z]{2}$/, BR: /^\d{5}-?\d{3}$/, SE: /^\d{3} ?\d{2}$/, CZ: /^\d{3} ?\d{2}$/, SK: /^\d{3} ?\d{2}$/, GR: /^\d{3} ?\d{2}$/, PL: /^\d{2}-?\d{3}$/, PT: /^\d{4}-?\d{3}$/,
  TW: /^\d{3}(\d{2,3})?$/, IL: /^\d{7}$/, IE: /^[A-Z]\d[\dW] ?[A-Z\d]{4}$/,
};
const POST_OPTIONAL = new Set(['IE', 'HK', 'MO', 'AE', 'QA']);
const STATE_REQUIRED = new Set(['US', 'CA', 'AU', 'CN', 'IN', 'BR', 'MX']);
export const postalRequired = cc => !!POST[cc] && !POST_OPTIONAL.has(cc);
export const stateRequired = cc => STATE_REQUIRED.has(cc);
export function checkPostal(cc, v) {
  const s = String(v || '').trim().toUpperCase(); if (!s) return '';
  const re = POST[cc] || /^[A-Z0-9][A-Z0-9 \-]{1,9}$/;
  return re.test(s) ? '' : 'format';
}

// ---------- phone numbers ----------
let phoneLib = null;
export function loadPhoneLib() {
  if (window.libphonenumber) return Promise.resolve(window.libphonenumber);
  if (!phoneLib) phoneLib = new Promise((res, rej) => { const s = document.createElement('script'); s.src = 'vendor/libphonenumber-max.js' + VQ; s.onload = () => res(window.libphonenumber); s.onerror = rej; document.head.appendChild(s); });
  return phoneLib;
}
export function dialCode(cc) { try { return cc && window.libphonenumber ? '+' + window.libphonenumber.getCountryCallingCode(cc) : ''; } catch (e) { return ''; } }
// {ok, intl}: intl is the number in international format, e.g. "+1 650 555 0100"
export function checkPhone(cc, v) {
  const L = window.libphonenumber, raw = String(v || '').trim();
  if (!raw) return { ok: true, intl: '' };
  if (!L) return { ok: raw.replace(/\D/g, '').length >= 7, intl: raw };
  try {
    const p = L.parsePhoneNumber(raw, raw.startsWith('+') ? undefined : cc || undefined);
    return p && p.isValid() ? { ok: true, intl: p.formatInternational(), shown: p.country === cc ? p.formatNational() : p.formatInternational() } : { ok: false, intl: raw };
  } catch (e) { return { ok: false, intl: raw }; }
}

// ---------- address suggestions: OpenStreetMap data via Photon (komoot) ----------
const NUMBER_FIRST = new Set(['US', 'CA', 'AU', 'NZ', 'GB', 'IE', 'FR', 'SG', 'MY', 'PH', 'IN', 'ZA', 'IL', 'HK']);
export function photonToAddress(p) {
  const cc = String(p.countrycode || '').toUpperCase();
  const street = p.street ? (p.housenumber ? (NUMBER_FIRST.has(cc) ? p.housenumber + ' ' + p.street : p.street + ' ' + p.housenumber) : p.street) : (p.name || '');
  const line1 = p.street && p.name && p.name !== p.street && p.type !== 'street' && p.type !== 'house' ? p.name + ', ' + street : street;
  return { line1, city: p.city || p.town || p.village || p.locality || p.district || p.county || '', state: p.state || '', postal: p.postcode || '', cc };
}
export function photonLabel(p) {
  const a = photonToAddress(p);
  return [a.line1, a.city, [a.state, a.postal].filter(Boolean).join(' '), p.country].filter(Boolean).join(', ');
}
// Generic suggestion list under an input. fetcher(q) resolves to [{label, sub, data}]; free text is always allowed.
export function attachSuggest(input, fetcher, onPick, footer, minLen = 3) {
  if (input._suggest) return; input._suggest = true;
  const box = document.createElement('ul'); box.className = 'suggest'; box.setAttribute('role', 'listbox'); box.hidden = true;
  input.setAttribute('autocomplete', 'off'); input.setAttribute('aria-autocomplete', 'list');
  input.insertAdjacentElement('afterend', box);
  let timer = 0, seq = 0, items = [], active = -1;
  const close = () => { box.hidden = true; active = -1; input.setAttribute('aria-expanded', 'false'); };
  const pick = i => { const it = items[i]; if (!it) return; close(); onPick(it.data, it); };
  const paint = () => {
    box.innerHTML = items.map((it, i) => '<li role="option" data-i="' + i + '"' + (i === active ? ' aria-selected="true"' : '') + '>' + esc(it.label) + (it.sub ? '<small>' + esc(it.sub) + '</small>' : '') + '</li>').join('') +
      (footer ? '<li class="osm" aria-hidden="true">' + esc(footer) + '</li>' : '');
    box.hidden = !items.length; input.setAttribute('aria-expanded', String(!!items.length));
  };
  input.addEventListener('input', () => {
    clearTimeout(timer); const q = input.value.trim();
    if (q.length < minLen) { items = []; close(); return; }
    timer = setTimeout(async () => {
      const my = ++seq;
      try { const r = await fetcher(q); if (my !== seq) return; items = r.slice(0, 6); active = -1; paint(); } catch (e) { if (my === seq) { items = []; close(); } }
    }, 380);
  });
  input.addEventListener('keydown', e => {
    if (box.hidden) return;
    if (e.key === 'ArrowDown' || e.key === 'ArrowUp') { e.preventDefault(); active = (active + (e.key === 'ArrowDown' ? 1 : -1) + items.length) % items.length; paint(); }
    else if (e.key === 'Enter' && active >= 0) { e.preventDefault(); pick(active); }
    else if (e.key === 'Escape') close();
  });
  box.addEventListener('mousedown', e => { const li = e.target.closest('li[data-i]'); if (li) { e.preventDefault(); pick(+li.dataset.i); } });
  input.addEventListener('blur', () => setTimeout(close, 150));
}
// street field: OpenStreetMap addresses for the selected country
export function attachAddressSuggest(input, getCountry, onPick, lang) {
  attachSuggest(input, async q => {
    const r = await fetch('https://photon.komoot.io/api/?limit=12&q=' + encodeURIComponent(q) + (lang === 'en' ? '&lang=en' : ''));
    if (!r.ok) return [];
    const cc = getCountry(), j = await r.json();
    let f = (j.features || []).filter(x => x.properties && (x.properties.street || x.properties.housenumber || x.properties.type === 'house' || x.properties.name));
    if (cc) f = f.filter(x => String(x.properties.countrycode || '').toUpperCase() === cc);
    return f.map(x => ({ label: photonLabel(x.properties), data: photonToAddress(x.properties) }));
  }, a => onPick(a), lang === 'en' ? 'Address suggestions © OpenStreetMap contributors' : '地址建议 © OpenStreetMap 贡献者', 4);
}
// organization field: registered legal names from the GLEIF LEI register (open data, no key), filtered by country
const titleCase = s => /[a-z]/.test(s) ? s : s.toLowerCase().replace(/(^|[\s\-\/(&.,'])([a-zà-ÿ])/g, (m, a, b) => a + b.toUpperCase());
export function attachOrgSuggest(input, getCountry, onPick, lang) {
  attachSuggest(input, async q => {
    const cc = getCountry();
    const u = 'https://api.gleif.org/api/v1/lei-records?page[size]=10&filter[fulltext]=' + encodeURIComponent(q) + (cc ? '&filter[entity.legalAddress.country]=' + cc : '');
    const r = await fetch(u, { headers: { Accept: 'application/vnd.api+json' } });
    if (!r.ok) return [];
    const j = await r.json(), seen = new Set();
    return (j.data || []).map(d => d.attributes && d.attributes.entity).filter(e => e && e.legalName && e.legalName.name && e.status !== 'INACTIVE')
      .filter(e => { const k = e.legalName.name.toUpperCase(); if (seen.has(k)) return false; seen.add(k); return true; })
      .map(e => { const a = e.legalAddress || {}; return { label: e.legalName.name, sub: [a.city && titleCase(a.city), a.country && countryName(a.country, lang)].filter(Boolean).join(' · '), data: { name: e.legalName.name, cc: a.country || '' } }; });
  }, n => onPick(n), lang === 'en' ? 'Registered names from the GLEIF LEI register · not listed? Just type your legal name' : '注册名称来自 GLEIF LEI 公开登记库 · 没有找到？直接输入贵机构的法定名称即可', 3);
}
const esc = s => String(s).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
