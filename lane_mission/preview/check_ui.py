from pathlib import Path
import subprocess,tempfile
html=Path(__file__).with_name('dashboard.html').read_text(encoding='utf-8')
script=html.split('<script>',1)[1].split('</script>',1)[0]
with tempfile.TemporaryDirectory() as folder:
    path=Path(folder)/'dashboard.js';path.write_text(script,encoding='utf-8')
    subprocess.run(['node','--check',str(path)],check=True)
print('PASS: dashboard JavaScript syntax')
