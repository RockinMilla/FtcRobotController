package org.firstinspires.ftc.teamcode;

import android.util.Log;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.UUID;

/**
 * Records both shooters and serves live and multi-attempt graphs over USB.
 * Run "adb forward tcp:8001 tcp:8001" and open http://localhost:8001.
 */
public class VelocityGraph {
    private static final String TAG = "VelocityGraph";
    public static final int PORT = 8001;
    private static final String VERSION = "v20261111-02";
    private static final int RETENTION_LIMIT = 100;
    private static final int SAMPLE_LIMIT = 20000;
    private static final Object HISTORY_LOCK = new Object();
    private static final List<Attempt> HISTORY = new ArrayList<>();
    private static final VelocityGraph INSTANCE = new VelocityGraph();

    private VelocityGraph() {
    }

    public static VelocityGraph getInstance() {
        return INSTANCE;
    }

    private static final class Attempt {
        final String id = UUID.randomUUID().toString();
        final String label;
        final long startedAt = System.currentTimeMillis();
        final long startNanos = System.nanoTime();
        final List<JSONObject> samples = new ArrayList<>();
        boolean complete;
        boolean truncated;
        boolean stoppedEarly;

        Attempt(String label) {
            this.label = label;
        }
    }

    private static final String PAGE = "<!DOCTYPE html><html><head><meta charset='utf-8'>"
            + "<meta name='viewport' content='width=device-width, initial-scale=1'>"
            + "<title>Shooter Velocity</title>"
            + "<style>html{height:100%}body{font-family:sans-serif;margin:0;padding:8px;"
            + "height:100%;box-sizing:border-box;display:flex;flex-direction:column;background:#fff;color:#222}"
            + "#v,#current-p,#current-f,#res{font-size:32px;font-weight:bold}"
            + "button{font-size:18px;padding:4px 12px}"
            + ".heading{display:flex;align-items:baseline;flex-wrap:wrap;gap:0 8px}"
            + ".heading h2{font-size:20px;margin:0}"
            + ".settings{display:flex;align-items:baseline;flex-wrap:wrap;gap:0 12px}"
            + ".settings>span{white-space:nowrap}"
            + ".spin-up{margin-left:auto;white-space:nowrap}"
            + "canvas{display:block;flex:1;min-height:0;min-width:0;width:100%;height:0;"
            + "box-sizing:border-box;border:1px solid #ccc;cursor:crosshair}"
            + "table{border-collapse:collapse;margin-top:6px}"
            + "td,th{border:1px solid #ccc;padding:4px 10px;text-align:right}th{background:#f0f0f0}"
            + "tr.best td{background:#c8e6c9}td.top{font-weight:bold;color:#1b5e20}"
            + "dialog{border:1px solid #999;border-radius:6px;padding:10px}"
            + "</style></head><body>"
            + "<div class='heading'><h2 id='shooter-title'></h2>"
            + "<div class='spin-up'>Spin-up time: <span id='res'>--</span></div></div>"
            + "<div class='settings'><span>Target Velocity: <span id='v'>--</span></span>"
            + "<span>P: <span id='current-p'>--</span></span>"
            + "<span>F: <span id='current-f'>--</span></span></div>"
            + "<canvas id='c'></canvas>"
            + "<div>Hover to read time and speed. Tap the graph to mark a shot Made or Missed.</div>"
            + "<div id='out' style='display:none'></div>"
            + "<dialog id='shot-result' aria-label='Record shot result'><p id='shot-time'></p>"
            + "<button id='made' type='button'>Made</button> "
            + "<button id='missed' type='button'>Missed</button> "
            + "<button id='delete-shot' type='button' disabled>Delete</button> "
            + "<button id='cancel-shot' type='button'>Cancel</button></dialog>"
            + "<script>"
            + "var WINDOW_MS=15000,KEEP_MS=60000,pts=[],saved=[],frozen=false,frozenAt=0,idle=true,showMM=false,"
            + "autoFrozen=false,runId=null,ignoredFinish=null,"
            + "startT=null,reachT=null,target=null,pval=null,fval=null,mouseX=null,W=0,H=0,END=0,"
            + "spinBandSince=null,spinLastT=null,spinTarget=null,SPIN_BAND_FRAC=0.05,SPIN_SETTLE_MS=300,"
            + "shots=[],inDip=false,dipDeleted=false,dipStart=0,dipBase=0,minV=0,maxV=0,dipTarget=null,base=null,DIP_FRAC=0.04,"
            + "BAND_MIN_FRAC=0.01,SETTLE_MS=500,inBandSince=null,stableDev=0,baseDev=0,dipBand=0,"
            + "hist=[],excl=[],shotLog=[],cfgList=[],cfgMap={},curKey=null,curCi=-1,inTrans=false,"
            + "lastList=[],lastBest=null,"
            + "transStart=0,dipCi=0,"
            + "c=document.getElementById('c'),g=c.getContext('2d'),"
            + "res=document.getElementById('res');"
            + "var markDialog=document.getElementById('shot-result'),pendingMark=null,pendingDetectedShot=null;"
            + "var shotMotor=new URLSearchParams(window.location.search).get('motor')==='left'?'left':'right';"
            + "document.getElementById('shooter-title').textContent="
            + "(shotMotor==='left'?'Left':'Right')+' Shooter';"
            // Mean of the last second if the velocity has settled, otherwise null. Also records
            // the largest deviation from that mean (the normal noise) in stableDev.
            + "function stable(now){var r=pts.filter(function(p){return now-p.t<=1000});"
            + "if(r.length<10)return null;var s=0;r.forEach(function(p){s+=p.v});var m=s/r.length;"
            + "if(m<=50)return null;var d=0;"
            + "for(var i=0;i<r.length;i++){var e=Math.abs(r[i].v-m);if(e>0.03*m)return null;"
            + "d=Math.max(d,e)}stableDev=d;return m}"
            // Spin-up ends after 0.3 s continuously within 5% of target; gaps break continuity.
            + "function spinUp(t,v){"
            + "if(v<=50){idle=true;spinBandSince=null;spinLastT=null;spinTarget=null;"
            + "if(reachT===null){if(startT!==null)excl.push({start:startT,end:t});"
            + "startT=null;res.textContent='--'}return}"
            + "if(idle){idle=false;startT=t;reachT=null;spinBandSince=null;spinLastT=null;spinTarget=null}"
            + "if(reachT!==null)return;"
            + "if(target===null||target<=50){spinBandSince=null;spinLastT=t;"
            + "res.textContent='--';return}"
            + "res.textContent='--';"
            + "if(spinTarget!==target){spinTarget=target;spinBandSince=null}"
            + "if(spinLastT!==null&&(t<=spinLastT||t-spinLastT>250))spinBandSince=null;"
            + "spinLastT=t;"
            + "if(Math.abs(v-target)>SPIN_BAND_FRAC*target){spinBandSince=null;return}"
            + "if(spinBandSince===null)spinBandSince=t;"
            + "if(t-spinBandSince>=SPIN_SETTLE_MS){reachT=t;excl.push({start:startT,end:reachT});"
            + "res.textContent=((reachT-startT)/1000).toFixed(2)+' s'}}"
            // A sudden dip below the last steady speed is a shot. Recovery is timed from the
            // start of the dip until the speed is back within its normal pre-shot noise
            // (at least 1%) of that steady speed and stays there for 0.5 s.
            + "function shotTrack(t,v){"
            + "if(v<=50){if(inDip)excl.push({start:dipStart,end:t});inDip=false;base=null;return}"
            + "if(!inDip){var m=stable(t);if(m!==null){base=m;baseDev=stableDev;return}"
            + "if(base!==null&&v<base*(1-DIP_FRAC)){inDip=true;dipDeleted=false;dipBase=base;minV=v;maxV=v;"
            + "dipTarget=target;dipStart=t;"
            + "dipBand=Math.max(1.2*baseDev,BAND_MIN_FRAC*base);inBandSince=null;dipCi=curCi;"
            + "for(var i=pts.length-1;i>=0;i--){if(pts[i].v>=base*0.99){dipStart=pts[i].t;break}}"
            + "}return}"
            + "minV=Math.min(minV,v);maxV=Math.max(maxV,v);"
            + "if(Math.abs(v-dipBase)<=dipBand){if(inBandSince===null)inBandSince=t;"
            + "if(t-inBandSince>=SETTLE_MS){inDip=false;var sh={start:dipStart,end:inBandSince,"
            + "base:dipBase,min:minV,max:maxV,target:dipTarget,band:dipBand,c:dipCi,deleted:dipDeleted,"
            + "secs:(inBandSince-dipStart)/1000};"
            + "shots.push(sh);shotLog.push(sh);excl.push({start:dipStart,end:inBandSince});"
            + "return}}"
            + "else inBandSince=null;"
            + "if(t-dipStart>10000){inDip=false;base=null;excl.push({start:dipStart,end:t})}}"
            // After a change of target speed or P, samples are not steady until the speed settles.
            + "function transTrack(t){if(!inTrans||t-transStart<1000)return;"
            + "if(stable(t)===null)return;inTrans=false;excl.push({start:transStart,end:t})}"
            + "function track(t,v){spinUp(t,v);shotTrack(t,v);transTrack(t)}"
            + "function X(t){return W-(END-t)/WINDOW_MS*W}"
            + "function nearest(mx){var marked=null,md=8;saved.forEach(function(s){"
            + "if(END-s.t>WINDOW_MS||s.t>END)return;var d=Math.abs(X(s.t)-mx);"
            + "if(d<=md){md=d;marked=s}});if(marked)return marked;"
            + "var best=null,bd=1e9;pts.forEach(function(p){"
            + "if(END-p.t>WINDOW_MS||p.t>END)return;var d=Math.abs(X(p.t)-mx);"
            + "if(d<bd){bd=d;best=p}});return best}"
            + "function detectedShotAt(p){var s=shots.find(function(s){"
            + "return !s.deleted&&p.t>=s.start&&p.t<=s.end+SETTLE_MS});"
            + "return s||(inDip&&!dipDeleted&&p.t>=dipStart?{start:dipStart,end:END}:null)}"
            // Time is shown after the spin-up start when there is one, otherwise relative to now.
            + "function label(p){if(startT!==null)return((p.t-startT)/1000).toFixed(2)+' s after start';"
            + "return((p.t-END)/1000).toFixed(2)+' s (vs now)'}"
            + "function tip(text,x,y){g.font='14px sans-serif';var tw=g.measureText(text).width+10,"
            + "bx=Math.min(Math.max(2,x-tw/2),W-tw-2),by=Math.max(2,y-30);"
            + "g.fillStyle='rgba(255,255,255,0.95)';g.fillRect(bx,by,tw,20);"
            + "g.strokeStyle='#999';g.lineWidth=1;g.strokeRect(bx,by,tw,20);"
            + "g.fillStyle='#222';g.fillText(text,bx+5,by+15)}"
            + "function dot(x,y,col){g.fillStyle=col;g.beginPath();g.arc(x,y,5,0,6.2832);g.fill()}"
            + "function draw(){var dpr=window.devicePixelRatio||1;"
            + "c.width=Math.round(c.clientWidth*dpr);c.height=Math.round(c.clientHeight*dpr);"
            + "g.setTransform(dpr,0,0,dpr,0,0);"
            + "W=c.clientWidth;H=c.clientHeight-22;END=frozen?frozenAt:Date.now();"
            + "var max=100;if(target!==null)max=Math.max(max,target);"
            + "pts.forEach(function(p){if(END-p.t<=WINDOW_MS)max=Math.max(max,p.v)});"
            + "max=Math.ceil(max*1.1/100)*100;"
            + "function Y(v){return H-v/max*H}"
            + "g.clearRect(0,0,W,c.clientHeight);g.font='14px sans-serif';g.lineWidth=1;"
            + "for(var i=0;i<=4;i++){var y=H-i*H/4;g.strokeStyle='#ddd';g.beginPath();"
            + "g.moveTo(0,y);g.lineTo(W,y);g.stroke();g.fillStyle='#666';"
            + "g.fillText(Math.round(max*i/4),4,y-3)}"
            + "for(var s=0;s<=WINDOW_MS/1000;s++){var x=W-s*1000/WINDOW_MS*W;"
            + "g.strokeStyle='#eee';g.beginPath();g.moveTo(x,0);g.lineTo(x,H);g.stroke();"
            + "g.fillStyle='#666';"
            + "g.fillText(s===0?'now':'-'+s+'s',Math.max(2,Math.min(x-10,W-30)),H+16)}"
            + "if(target!==null){var ty=Y(target);g.strokeStyle='#ef6c00';g.lineWidth=2;"
            + "g.setLineDash([10,5]);g.beginPath();g.moveTo(0,ty);g.lineTo(W,ty);g.stroke();"
            + "g.setLineDash([]);g.fillStyle='#ef6c00';g.fillText('target '+Math.round(target),44,ty-5)}"
            + "function mark(t,text,col){if(t===null||END-t>WINDOW_MS)return;var x=X(t);"
            + "g.strokeStyle=col;g.lineWidth=2;g.setLineDash([6,4]);g.beginPath();"
            + "g.moveTo(x,0);g.lineTo(x,H);g.stroke();g.setLineDash([]);"
            + "g.fillStyle=col;g.fillText(text,x+4,14)}"
            + "mark(startT,'start','#2e7d32');mark(reachT,'at speed','#c62828');"
            // Min and max of the visible samples that are not spin-up or part of a shot.
            + "if(showMM){var lo=null,hi=null;pts.forEach(function(p){"
            + "if(p.v<=50||END-p.t>WINDOW_MS||p.t>END)return;"
            + "if(inDip&&p.t>=dipStart)return;"
            + "if(startT!==null&&p.t>=startT&&(reachT===null||p.t<=reachT))return;"
            + "for(var i=0;i<shots.length;i++){if(p.t>=shots[i].start&&p.t<=shots[i].end)return}"
            + "if(lo===null||p.v<lo)lo=p.v;if(hi===null||p.v>hi)hi=p.v});"
            + "if(lo!==null){[[hi,'max ',-4],[lo,'min ',14]].forEach(function(a){var y=Y(a[0]);"
            + "g.strokeStyle='#00897b';g.lineWidth=1.5;g.setLineDash([3,3]);g.beginPath();"
            + "g.moveTo(0,y);g.lineTo(W,y);g.stroke();g.setLineDash([]);g.fillStyle='#00897b';"
            + "g.fillText(a[1]+Math.round(a[0])+(a[2]<0?' (range '+Math.round(hi-lo)+')':''),"
            + "W-170,y+a[2])})}}"
            + "shots.filter(function(s){return !s.deleted})"
            + ".concat(inDip&&!dipDeleted?[{start:dipStart,end:END,secs:null}]:[]).forEach(function(s){"
            + "if(END-s.end>WINDOW_MS)return;var x1=Math.max(0,X(s.start)),x2=Math.min(W,X(s.end));"
            + "g.fillStyle='rgba(106,27,154,0.15)';g.fillRect(x1,0,Math.max(2,x2-x1),H);"
            + "g.fillStyle='#6a1b9a';g.fillText(s.secs!==null?s.secs.toFixed(2)+' s':'recovering...',"
            + "x1+4,34)});"
            + "g.strokeStyle='#1565c0';g.lineWidth=2;g.beginPath();var first=true;"
            + "pts.forEach(function(p){if(END-p.t>WINDOW_MS||p.t>END)return;"
            + "var x=X(p.t),y=Y(p.v);if(first){g.moveTo(x,y);first=false}else g.lineTo(x,y)});"
            + "g.stroke();"
            + "saved.forEach(function(s){if(END-s.t>WINDOW_MS||s.t>END)return;"
            + "var x=X(s.t),y=Y(s.v);dot(x,y,s.result==='Made'?'#2e7d32':'#c62828');"
            + "tip(s.result+', '+Math.round(s.v)+' ticks/s, '+s.label,x,y)});"
            + "if(mouseX!==null){var p=nearest(mouseX);if(p){var hx=X(p.t),hy=Y(p.v);"
            + "var marked=saved.find(function(s){return s.t===p.t});"
            + "g.strokeStyle='#999';g.lineWidth=1;g.beginPath();g.moveTo(hx,0);g.lineTo(hx,H);g.stroke();"
            + "dot(hx,hy,marked?(marked.result==='Made'?'#2e7d32':'#c62828'):'#1565c0');"
            + "tip((marked?marked.result+', ':'')+Math.round(p.v)+' ticks/s, '+label(p),hx,hy)}}"
            + "}"
            + "function num(s){var n=parseFloat(s);return isNaN(n)?null:n}"
            + "function fmt(x){return x===null?'--':Math.round(x*10)/10}"
            + "function showSettings(){document.getElementById('v').textContent=fmt(target);"
            + "document.getElementById('current-p').textContent=pval===null?'--':pval;"
            + "document.getElementById('current-f').textContent=fval===null?'--':fval}"
            // Summary per (target speed, P): steady min/max, shots and average recovery time.
            // Spin-ups, shots and the settling after a change of speed or P are left out of min/max.
            + "function analyze(){var rows={},now=Date.now(),open=excl.slice(),prev=null;"
            + "if(startT!==null&&reachT===null)open.push({start:startT,end:now});"
            + "if(inDip)open.push({start:dipStart,end:now});"
            + "if(inTrans)open.push({start:transStart,end:now});"
            + "function row(c){if(!rows[c])rows[c]={c:cfgList[c],min:null,max:null,n:0,s:0,q:0,ms:0,"
            + "secs:[],made:0,missed:0};"
            + "return rows[c]}"
            + "hist.forEach(function(h){if(h.v<=50){prev=null;return}"
            + "for(var i=0;i<open.length;i++){"
            + "if(h.t>=open[i].start&&h.t<=open[i].end){prev=null;return}}"
            + "var r=row(h.c);"
            // Count only contiguous qualifying samples; a gap over five polling periods is not data.
            + "if(prev!==null&&prev.c===h.c&&h.t>prev.t&&h.t-prev.t<=250){"
            + "var blocked=open.some(function(e){return e.start<h.t&&e.end>prev.t});"
            + "if(!blocked)r.ms+=h.t-prev.t}prev=h;"
            + "r.n++;r.s+=h.v;r.q+=h.v*h.v;if(r.min===null||h.v<r.min)r.min=h.v;"
            + "if(r.max===null||h.v>r.max)r.max=h.v});"
            + "shotLog.forEach(function(s){if(!s.deleted)row(s.c).secs.push(s.secs)});"
            + "saved.forEach(function(s){var r=row(s.c);"
            + "if(s.result==='Made')r.made++;else if(s.result==='Missed')r.missed++});"
            + "var list=[];for(var k in rows){var r=rows[k];"
            + "if(r.n>=10||r.secs.length||r.made||r.missed)list.push(r)}"
            + "list.sort(function(a,b){return(a.c.target-b.c.target)||(a.c.p-b.c.p)||(a.c.f-b.c.f)});"
            // Variance is the standard deviation of the steady speed. The best setting has the
            // fastest average recovery; std dev only decides between recoveries within 0.05 s.
            + "list.forEach(function(r){"
            + "r.sd=r.ms>20000?Math.sqrt(Math.max(0,r.q/r.n-Math.pow(r.s/r.n,2))):null;"
            + "var s=0;r.secs.forEach(function(x){s+=x});r.avg=r.secs.length?s/r.secs.length:null});"
            + "var ok=list.filter(function(r){return r.sd!==null&&r.avg!==null}),best=null,"
            + "lowSd=null,fastRec=null;"
            + "if(ok.length>=2){var bySd=ok.slice().sort(function(a,b){return a.sd-b.sd}),"
            + "byAvg=ok.slice().sort(function(a,b){return a.avg-b.avg});lowSd=bySd[0];fastRec=byAvg[0];"
            + "best=fastRec;ok.forEach(function(r){"
            + "if(r.avg-fastRec.avg<=0.05&&r.sd<best.sd)best=r})}"
            + "function td(x,top){return'<td'+(top?' class=\"top\"':'')+'>'+x+'</td>'}"
            + "lastList=list;lastBest=best;"
            + "var out=document.getElementById('out'),h;"
            + "if(!list.length){h='<p>Not enough data yet. Run the shooter at a steady speed.</p>'}"
            + "else{h='<table><tr><th>Velocity</th><th>P</th><th>F</th><th>Min</th><th>Max</th>"
            + "<th>Range</th><th>Steady data</th><th>Std dev</th><th>Shots</th>"
            + "<th>Made</th><th>Missed</th><th>Avg recovery</th></tr>';"
            + "list.forEach(function(r){"
            + "h+=(r===best?'<tr class=\"best\">':'<tr>')+td(fmt(r.c.target))+td(fmt(r.c.p))"
            + "+td(fmt(r.c.f))"
            + "+td(r.n?Math.round(r.min):'--')+td(r.n?Math.round(r.max):'--')"
            + "+td(r.n?Math.round(r.max-r.min):'--')+td((r.ms/1000).toFixed(2)+' s')"
            + "+td(r.sd===null?'--':r.sd.toFixed(1),r===lowSd)"
            + "+td(r.secs.length)+td(r.made)+td(r.missed)"
            + "+td(r.avg===null?'--':r.avg.toFixed(2)+' s',r===fastRec)+'</tr>'});"
            + "h+='</table>';"
            + "if(best)h+='<p><b>Best: target '+fmt(best.c.target)+', P '+fmt(best.c.p)+', F '"
            + "+fmt(best.c.f)+'</b> (std dev '"
            + "+best.sd.toFixed(1)+', avg recovery '+best.avg.toFixed(2)+' s). Green row: fastest "
            + "average recovery (std dev only breaks ties within 0.05 s). Bold: lowest variance, "
            + "fastest recovery.</p>';"
            + "}"
            + "if(saved.length){h+='<table><tr><th>Shot time</th><th>Velocity</th><th>Result</th></tr>';"
            + "saved.forEach(function(s){h+='<tr>'+td(s.label)+td(Math.round(s.v))"
            + "+td(s.result)+'</tr>'});h+='</table>'}"
            + "out.innerHTML=h}"
            + "function poll(){if(frozen&&!autoFrozen)return;var x=new XMLHttpRequest();x.open('GET','/v'+window.location.search);"
            + "x.onload=function(){var a=x.responseText.split(',');var v=num(a[0]);"
            + "if(frozen&&!autoFrozen)return;"
            + "var nextRun=a[4]||'';if(nextRun!==runId){runId=nextRun;ignoredFinish=null;"
            + "if(autoFrozen){autoFrozen=false;frozen=false}}"
            + "if(a[5]==='true'&&ignoredFinish!==runId){if(autoFrozen)return;autoFrozen=true;frozen=true;"
            + "frozenAt=Date.now()}"
            + "else if(autoFrozen){autoFrozen=false;frozen=false}"
            + "if(v===null||(frozen&&!autoFrozen)){if(autoFrozen)draw();return;}"
            + "target=num(a[1]);pval=num(a[2]);fval=num(a[3]);"
            + "var t=Date.now();if(autoFrozen)frozenAt=t;"
            + "var key=(target===null?'-':Math.round(target))+'|'+(pval===null?'-':pval)"
            + "+'|'+(fval===null?'-':fval);"
            + "if(key!==curKey){curKey=key;"
            + "if(!(key in cfgMap)){cfgMap[key]=cfgList.length;"
            + "cfgList.push({target:target,p:pval,f:fval})}"
            + "curCi=cfgMap[key];if(!inTrans){inTrans=true;transStart=t}}"
            + "hist.push({t:t,v:v,c:curCi});if(hist.length>200000)hist.splice(0,20000);"
            + "pts.push({t:t,v:v,c:curCi,attemptId:a[6]||'',runTime:num(a[7])});"
            + "pts=pts.filter(function(p){return t-p.t<=KEEP_MS});track(t,v);"
            + "showSettings();draw()};x.send()}"
            + "function setFrozen(next,time){if(autoFrozen)ignoredFinish=runId;"
            + "autoFrozen=false;frozen=next;if(frozen)frozenAt=time;draw()}"
            + "function setMinMax(next){showMM=next;draw()}"
            // Returns the same analysis rows for the dashboard's combined CSV download.
            + "function getSettingsRows(){analyze();"
            + "document.getElementById('out').style.display='none';draw();var rows=[];"
            + "lastList.forEach(function(r){var n=function(x){return x===null?'':x};"
            + "rows.push([n(r.c.target),n(r.c.p),n(r.c.f),r.n?Math.round(r.min):'',"
            + "r.n?Math.round(r.max):'',r.n?Math.round(r.max-r.min):'',(r.ms/1000).toFixed(3),"
            + "r.sd===null?'':r.sd.toFixed(2),r.secs.length,r.avg===null?'':r.avg.toFixed(3),"
            + "r===lastBest?'yes':''])});"
            + "return rows}"
            + "function recordShot(result){pendingMark.result=result;"
            + "if(saved.indexOf(pendingMark)===-1)saved.push(pendingMark);"
            + "if(parent!==window)parent.recordShotResult(shotMotor,pendingMark);"
            + "mouseX=null;markDialog.close();draw()}"
            + "document.getElementById('made').onclick=function(){recordShot('Made')};"
            + "document.getElementById('missed').onclick=function(){recordShot('Missed')};"
            + "document.getElementById('delete-shot').onclick=function(){var detected=null;"
            + "if(pendingDetectedShot){detected=shots.find(function(s){"
            + "return s.start===pendingDetectedShot.start&&!s.deleted});"
            + "if(!detected&&inDip&&!dipDeleted&&dipStart===pendingDetectedShot.start)"
            + "detected={start:dipStart,end:END}}"
            + "if(saved.indexOf(pendingMark)===-1&&!detected){"
            + "document.getElementById('shot-time').textContent='No detected or recorded shot selected.';return}"
            // Keep invalid shot samples excluded from steady-speed statistics and Min/Max.
            + "if(detected){shots.concat(shotLog).forEach(function(s){"
            + "if(s.start===detected.start)s.deleted=true});"
            + "if(inDip&&dipStart===detected.start)dipDeleted=true}"
            + "var removed=saved.filter(function(s){return s===pendingMark||"
            + "(detected&&s.t>=detected.start&&s.t<=detected.end+SETTLE_MS)});"
            + "saved=saved.filter(function(s){return removed.indexOf(s)===-1});"
            + "if(parent!==window){removed.forEach(function(s){parent.removeShotResult(shotMotor,s.t)});"
            + "parent.analyzeShots();parent.analyze()}"
            + "mouseX=null;markDialog.close();draw()};"
            + "document.getElementById('cancel-shot').onclick=function(){markDialog.close()};"
            + "markDialog.addEventListener('close',function(){pendingMark=null;pendingDetectedShot=null});"
            + "c.onmousemove=function(e){mouseX=e.offsetX;if(frozen)draw()};"
            + "c.onmouseleave=function(){mouseX=null;if(frozen)draw()};"
            + "c.onclick=function(e){var p=nearest(e.offsetX);"
            + "pendingMark=p?(saved.find(function(s){return s.t===p.t})"
            + "||{t:p.t,v:p.v,c:p.c,label:label(p),attemptId:p.attemptId,runTime:p.runTime}):null;"
            + "pendingDetectedShot=p?detectedShotAt(p):null;"
            + "document.getElementById('shot-time').textContent=p?"
            + "(pendingDetectedShot?'Detected shot at ':'Shot at ')+pendingMark.label+': '+Math.round(p.v):"
            + "'No live data yet. Wait for shooter readings.';"
            + "document.getElementById('made').disabled=!p;"
            + "document.getElementById('missed').disabled=!p;"
            + "document.getElementById('delete-shot').disabled="
            + "saved.indexOf(pendingMark)===-1&&!pendingDetectedShot;"
            + "markDialog.showModal()};"
            + "window.addEventListener('resize',draw);"
            + "setInterval(poll,50);"
            + "</script></body></html>";

    private volatile double value;
    private volatile double target = Double.NaN;
    private volatile double pValue = Double.NaN;
    private volatile double fValue = Double.NaN;
    private volatile double leftValue = Double.NaN;
    private volatile double leftTarget = Double.NaN;
    private volatile double leftPValue = Double.NaN;
    private Attempt attempt;
    private long lastSampleNanos;
    private String dashboardPage;
    private volatile boolean running;
    private ServerSocket serverSocket;
    private Thread thread;
    private volatile boolean sampling;
    private Thread sampler;
    private volatile LinearOpMode recordingOpMode;
    private long liveRunId;
    private String liveAttemptId = "";
    private double liveAttemptTime;
    private boolean liveFrozen;

    public synchronized void start() {
        if (running) {
            return;
        }
        try {
            try (InputStream input = AppUtil.getDefContext().getAssets()
                    .open("velocity-graph.html");
                 ByteArrayOutputStream output = new ByteArrayOutputStream()) {
                byte[] buffer = new byte[4096];
                int count;
                while ((count = input.read(buffer)) != -1) {
                    output.write(buffer, 0, count);
                }
                dashboardPage = new String(output.toByteArray(), StandardCharsets.UTF_8);
            }
            serverSocket = new ServerSocket();
            serverSocket.setReuseAddress(true);
            serverSocket.bind(new InetSocketAddress(PORT));
        } catch (IOException e) {
            Log.e(TAG, "Could not start graph server on port " + PORT, e);
            stop();
            throw new IllegalStateException("Could not start velocity graph", e);
        }
        running = true;
        thread = new Thread(this::serve, TAG);
        thread.setDaemon(true);
        thread.start();
    }

    public void setVelocity(double newValue) {
        value = newValue;
    }

    public void setTarget(double newTarget) {
        target = newTarget;
    }

    public void setPValue(double newPValue) {
        pValue = newPValue;
    }

    public void setFValue(double newFValue) {
        fValue = newFValue;
    }

    public void beginAttempt(String label) {
        synchronized (HISTORY_LOCK) {
            if (attempt != null) {
                throw new IllegalStateException("Finish the current shooting attempt first");
            }
            attempt = new Attempt(label);
            liveAttemptId = attempt.id;
            liveAttemptTime = 0;
            HISTORY.add(attempt);
            if (HISTORY.size() > RETENTION_LIMIT) {
                HISTORY.remove(0);
                Log.w(TAG, "Graph history reached 100 attempts; oldest attempt removed");
            }
            lastSampleNanos = 0;
            recordingOpMode = null;
            liveRunId++;
            liveFrozen = false;
        }
    }

    public void beginAttempt(String label, LinearOpMode opMode, RockinBot robot,
                             double leftSpeed, double rightSpeed, double leftP, double rightP) {
        if (!opMode.opModeIsActive()) {
            return;
        }
        LinearOpMode previousOpMode = recordingOpMode;
        if (previousOpMode != null && !previousOpMode.opModeIsActive()) {
            finishAttempt();
        }
        beginAttempt(label);
        recordingOpMode = opMode;
        Attempt recordingAttempt = attempt;
        sampling = true;
        sampler = new Thread(() -> {
            try {
                while (sampling && running && opMode.opModeIsActive()) {
                    double left = robot.getLeftShooterVelocity();
                    double right = robot.getRightShooterVelocity();
                    synchronized (HISTORY_LOCK) {
                        if (sampling && attempt == recordingAttempt) {
                            record(left, right, leftSpeed, rightSpeed, leftP, rightP);
                        }
                    }
                    Thread.sleep(50);
                }
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            } finally {
                completeAttempt(recordingAttempt, sampling);
            }
        }, "ShooterVelocitySampler");
        sampler.setDaemon(true);
        sampler.start();
    }

    public void record(double left, double right, double leftSpeed, double rightSpeed,
                       double leftP, double rightP) {
        synchronized (HISTORY_LOCK) {
            if (liveFrozen) {
                liveRunId++;
                liveFrozen = false;
            }
            leftValue = left;
            value = right;
            leftTarget = leftSpeed;
            target = rightSpeed;
            leftPValue = leftP;
            pValue = rightP;
            long now = System.nanoTime();
            liveAttemptId = attempt == null ? "" : attempt.id;
            liveAttemptTime = attempt == null ? 0 : (now - attempt.startNanos) / 1000000.0;
            if (attempt == null || now - lastSampleNanos < 50000000L) {
                return;
            }
            try {
                JSONObject sample = new JSONObject();
                sample.put("t", (now - attempt.startNanos) / 1000000.0);
                sample.put("l", left);
                sample.put("r", right);
                sample.put("lt", leftSpeed);
                sample.put("rt", rightSpeed);
                sample.put("lp", leftP);
                sample.put("rp", rightP);
                if (attempt.samples.size() == SAMPLE_LIMIT) {
                    attempt.samples.remove(0);
                    if (!attempt.truncated) {
                        Log.w(TAG, "Attempt exceeded 20000 samples; oldest samples removed");
                        attempt.truncated = true;
                    }
                }
                attempt.samples.add(sample);
                lastSampleNanos = now;
            } catch (JSONException e) {
                throw new IllegalArgumentException("Invalid shooter recording sample", e);
            }
        }
    }

    public void finishAttempt() {
        Attempt finishedAttempt;
        LinearOpMode opMode;
        synchronized (HISTORY_LOCK) {
            finishedAttempt = attempt;
            opMode = recordingOpMode;
            if (finishedAttempt != null && opMode != null && !opMode.opModeIsActive()) {
                finishedAttempt.stoppedEarly = true;
            }
        }
        sampling = false;
        Thread activeSampler = sampler;
        sampler = null;
        if (activeSampler != null) {
            activeSampler.interrupt();
            try {
                activeSampler.join(1000);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                Log.w(TAG, "Interrupted while stopping velocity sampler", e);
            }
            if (activeSampler.isAlive()) {
                Log.w(TAG, "Velocity sampler has not finished stopping");
            }
        }
        completeAttempt(finishedAttempt, opMode != null && !opMode.opModeIsActive());
    }

    private void completeAttempt(Attempt finishedAttempt, boolean stoppedEarly) {
        synchronized (HISTORY_LOCK) {
            if (finishedAttempt != null && attempt == finishedAttempt) {
                finishedAttempt.stoppedEarly |= stoppedEarly;
                finishedAttempt.complete = true;
                attempt = null;
                recordingOpMode = null;
                sampling = false;
                liveFrozen = true;
            }
        }
    }

    private String liveValue(boolean left) {
        synchronized (HISTORY_LOCK) {
            return (left ? leftValue + "," + leftTarget + "," + leftPValue + ",NaN"
                    : value + "," + target + "," + pValue + "," + fValue)
                    + "," + liveRunId + "," + liveFrozen + "," + liveAttemptId + "," + liveAttemptTime;
        }
    }

    private String attemptsJson() {
        JSONObject result = new JSONObject();
        synchronized (HISTORY_LOCK) {
            try {
                JSONArray attempts = new JSONArray();
                for (Attempt entry : HISTORY) {
                    JSONObject json = new JSONObject();
                    json.put("id", entry.id);
                    json.put("label", entry.label);
                    json.put("startedAt", entry.startedAt);
                    json.put("complete", entry.complete);
                    json.put("truncated", entry.truncated);
                    json.put("stoppedEarly", entry.stoppedEarly);
                    json.put("samples", new JSONArray(entry.samples));
                    attempts.put(json);
                }
                result.put("version", VERSION);
                result.put("retentionLimit", RETENTION_LIMIT);
                result.put("attempts", attempts);
            } catch (JSONException e) {
                throw new IllegalStateException("Could not serialize shooting attempts", e);
            }
            return result.toString();
        }
    }

    public void stop() {
        running = false;
        synchronized (HISTORY_LOCK) {
            if (attempt != null) {
                attempt.stoppedEarly = true;
            }
        }
        finishAttempt();
        try {
            if (serverSocket != null) {
                serverSocket.close();
            }
        } catch (IOException e) {
            Log.w(TAG, "Error closing graph server", e);
        }
    }

    private void serve() {
        while (running) {
            try (Socket socket = serverSocket.accept()) {
                socket.setSoTimeout(1000);
                BufferedReader in = new BufferedReader(
                        new InputStreamReader(socket.getInputStream(), StandardCharsets.US_ASCII));
                String requestLine = in.readLine();
                String path = requestLine != null && requestLine.startsWith("GET ")
                        ? requestLine.split(" ")[1] : "";
                String route = path.split("\\?", 2)[0];
                boolean wantsValue = route.equals("/v");
                boolean wantsAttempts = route.equals("/attempts");
                boolean left = path.equals("/v?motor=left") || path.equals("/single?motor=left");
                boolean found = wantsValue || wantsAttempts || route.equals("/")
                        || route.equals("/single");
                String body = wantsValue
                        ? liveValue(left)
                        : wantsAttempts ? attemptsJson()
                        : route.equals("/single") ? PAGE.replace("Shooter velocity (ticks/sec)",
                                (left ? "Left" : "Right") + " shooter velocity (ticks/sec)")
                        : found ? dashboardPage : "Not found";
                String type = wantsValue ? "text/plain"
                        : wantsAttempts ? "application/json" : "text/html";
                byte[] bytes = body.getBytes(StandardCharsets.UTF_8);
                String header = "HTTP/1.1 " + (found ? "200 OK" : "404 Not Found")
                        + "\r\nContent-Type: " + type
                        + "; charset=utf-8\r\nContent-Length: " + bytes.length
                        + "\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n";
                OutputStream out = socket.getOutputStream();
                out.write(header.getBytes(StandardCharsets.US_ASCII));
                out.write(bytes);
                out.flush();
            } catch (IOException e) {
                if (running) {
                    Log.w(TAG, "Graph request failed", e);
                }
            }
        }
    }
}
