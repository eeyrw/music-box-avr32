from pypdf import PdfReader

r = PdfReader(r'C:\Users\yuan\AppData\Local\Temp\ghidra_tmp\avr32_arch.pdf')
want = ('CPUCR', 'COMPARE', 'COUNT')
for i, p in enumerate(r.pages):
    t = p.extract_text() or ''
    u = t.upper()
    if ('COUNT' in u and 'COMPARE' in u) or 'CPUCR' in u:
        txt = t.encode('ascii', 'replace').decode()
        if 'COMPARE' in u or 'CPUCR' in u:
            print('\n===== PAGE', i + 1, '=====')
            print(txt[:4500])
