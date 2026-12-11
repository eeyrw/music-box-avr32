from pypdf import PdfReader

path = r'C:\Users\yuan\AppData\Local\Temp\ghidra_tmp\edbg.pdf'
reader = PdfReader(path)
for num in range(54, 60):
    text = reader.pages[num - 1].extract_text() or ''
    text = text.encode('ascii', 'replace').decode()
    print('\n===== PAGE', num, '=====')
    print(text)
