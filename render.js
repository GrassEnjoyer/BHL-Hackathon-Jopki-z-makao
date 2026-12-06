const {chromium}=require('playwright');const {spawn}=require('child_process');
const CWV=+process.argv[2]||1920, OUT=process.argv[3]||'video_raw.mp4', FPS=30, DUR=32;
(async()=>{
  const b=await chromium.launch();
  const p=await b.newPage({viewport:{width:CWV,height:Math.round(CWV*9/16)}});
  await p.addInitScript(v=>{window.CW=v},CWV);
  p.on('pageerror',e=>console.log('pageerror:',e.message));
  await p.goto('file:///home/claude/film/film.html');await p.waitForTimeout(500);
  const ff=spawn('ffmpeg',['-y','-loglevel','error','-f','image2pipe','-framerate',String(FPS),'-c:v','mjpeg','-i','-','-c:v','libx264','-preset','veryfast','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart',OUT],{stdio:['pipe','inherit','inherit']});
  const N=FPS*DUR;const t0=Date.now();
  for(let i=0;i<N;i++){
    const d=await p.evaluate(t=>{frame(t);return document.getElementById('c').toDataURL('image/jpeg',0.95)},i/FPS);
    const buf=Buffer.from(d.split(',')[1],'base64');
    if(!ff.stdin.write(buf))await new Promise(r=>ff.stdin.once('drain',r));
    if(i%60==0)console.log(i,'/',N,Math.round((Date.now()-t0)/1000)+'s');
  }
  ff.stdin.end();await new Promise(r=>ff.on('close',r));await b.close();console.log('done',Math.round((Date.now()-t0)/1000)+'s');
})();
