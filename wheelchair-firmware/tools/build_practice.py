"""Generate a self-contained practice copy of the live session interface."""
from pathlib import Path
from mac_capture import PAGE
tools = Path(__file__).resolve().parent
page = PAGE.split('button.onclick=async()=>')[0].replace('fetch(', 'mockFetch(')
page = page.replace('Connect receiver','Reset practice').replace('Disconnected · Notes available','Practice only · Simulated readings · No chair connection')
page = page.replace('Choose LEANReciever in Chrome. Use one connection only. Keep this tab and Terminal open.', 'Changes stay in this tab. Reset or reload to start over.').replace('Saved on this Mac in wheelchair-firmware/logs/live/ · SESSIONFILE','Practice notes disappear on reset.')
page = page.replace('LEAN / OFFLINE • GUIDED TUNING','LEAN / PRACTICE • SIMULATED').replace('<details><summary>How to select', '<button id="setupDemo">Practice setup from slot 1</button> <button hidden id="switch">Simulate switching to 2</button><details><summary>How to select')
page = page.replace('Read from chair.', 'Read from simulator.').replace('Parker’s tuning session','Parker’s tuning session · Demo')
page = page.replace('</style>', 'button,select{margin:3px 0}#state{font-weight:700}#summary{max-height:145px}#last{max-height:110px}</style>')
page = page.replace('SESSIONFILE','Practice only').replace('Live sessions also save a text report beside the CSV. ', '')
page += (tools/'practice.js').read_text() + '</script>\n'
assert 'navigator.serial' not in page and 'fetch(' not in page
(tools.parent/'LEAN Practice.html').write_text(page)
