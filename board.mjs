import { createServer } from 'node:http'
import { mkdirSync, readFileSync, writeFileSync, renameSync, readdirSync } from 'node:fs'
import { randomUUID } from 'node:crypto'

const [cmd, run, agent, state, task, note, approach, evidence, next, source] = process.argv.slice(2)
const root = new URL('./data/', import.meta.url)
const states = ['waiting','running','blocked','review','done','failed','stopped']
const valid = id => /^[a-z0-9][a-z0-9_-]{0,79}$/i.test(id || '')
mkdirSync(root,{recursive:true})

if (cmd === 'serve') {
  const port = 18436
  createServer((req,res)=>{
    res.setHeader('Cache-Control','no-store')
    res.setHeader('Content-Security-Policy',"default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline'; connect-src 'self'; frame-ancestors 'none'")
    const match = req.url.match(/^\/events\/([a-zA-Z0-9_-]+)$/)
    if (req.headers.host !== '127.0.0.1:'+port || req.method !== 'GET' ||
        req.url !== '/' && !valid(match?.[1])) return res.writeHead(404).end()
    try {
      if (!match) return res.writeHead(200,{'Content-Type':'text/html;charset=utf-8'})
        .end(readFileSync(new URL('./index.html',import.meta.url)))
      const dir = new URL(match[1]+'/',root)
      const list = readdirSync(dir).filter(f=>f.endsWith('.json')).sort()
      res.writeHead(200,{'Content-Type':'application/json'})
        .end('['+list.map(f=>readFileSync(new URL(f,dir),'utf8')).join(',')+']')
    } catch { res.writeHead(404).end() }
  }).listen(port,'127.0.0.1')
} else if (cmd === 'post' && valid(run) && valid(agent) && states.includes(state) && task && note) {
  const dir = new URL(run+'/',root)
  mkdirSync(dir,{recursive:true})
  const time = Date.now()
  // Publish complete events atomically, even with concurrent reporters.
  const key = time+'-'+randomUUID()
  const tmp = new URL(key+'.tmp',dir)
  writeFileSync(tmp,JSON.stringify({time,agent,state,task,note,approach,evidence,next,source}))
  renameSync(tmp,new URL(key+'.json',dir))
} else {
  throw Error('Expected serve or post RUN AGENT STATE TASK NOTE [APPROACH EVIDENCE NEXT SOURCE]')
}
