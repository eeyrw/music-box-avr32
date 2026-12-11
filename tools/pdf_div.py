from pypdf import PdfReader

r = PdfReader(r'C:\Users\yuan\AppData\Local\Temp\ghidra_tmp\avr32_arch.pdf')
for i, p in enumerate(r.pages):
    t = p.extract_text() or ''
    if 'DIVU' in t.upper() and ('LATENCY' in t.upper() or 'RESTRICT' in t.upper() or 'OPERATION' in t.upper() or 'RD+1' in t.upper() or 'R12' in t.upper()):
        txt = t.encode('ascii', 'replace').decode()
        print('\n===== PAGE', i + 1, '=====')
        print(txt[:6000])
