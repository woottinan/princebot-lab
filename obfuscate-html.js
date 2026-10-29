const fs = require('fs');
const JavaScriptObfuscator = require('javascript-obfuscator');

const src = __dirname + '/PuppyBot6Simulator (14).html';
const out = __dirname + '/PrincebotBlockCodeSimulator.html';

const html = fs.readFileSync(src, 'utf8');
let count = 0;

const result = html.replace(/<script>([\s\S]*?)<\/script>/g, (match, js) => {
  if (js.trim().length < 100) return match;
  try {
    const obf = JavaScriptObfuscator.obfuscate(js, {
      compact: true,
      controlFlowFlattening: false,
      stringArray: true,
      stringArrayEncoding: ['base64'],
      stringArrayThreshold: 0.75,
    });
    count++;
    return `<script>${obf.getObfuscatedCode()}</script>`;
  } catch(e) {
    console.warn('skip block:', e.message.slice(0,60));
    return match;
  }
});

fs.writeFileSync(out, result);
console.log(`Done — ${count} script blocks obfuscated → ${out}`);
