# ============================================================================
# Makefile — Compilazione modulare della Tesi LaTeX (UniSA)
# ============================================================================

MAIN     := main
PDFLATEX := pdflatex -interaction=nonstopmode -halt-on-error
BIBTEX   := bibtex

.PHONY: all quick zip clean distclean

all:
	$(PDFLATEX) $(MAIN).tex
	@if command -v $(BIBTEX) >/dev/null 2>&1 && grep -q '\\bibdata' $(MAIN).aux; then \
		$(BIBTEX) $(MAIN); \
		$(PDFLATEX) $(MAIN).tex; \
	fi
	$(PDFLATEX) $(MAIN).tex

quick:
	$(PDFLATEX) $(MAIN).tex

zip: clean
	rm -f tesi_overleaf.zip
	python3 -c "import os, zipfile; \
		exclude_dirs = {'.git'}; \
		exclude_files = {'Makefile', '.gitignore', 'main.pdf', 'tesi_overleaf.zip'}; \
		zf = zipfile.ZipFile('tesi_overleaf.zip', 'w', zipfile.ZIP_DEFLATED); \
		[zf.write(os.path.join(r, f)) for r, dirs, files in os.walk('.') \
			if not any(d in exclude_dirs for d in r.split(os.sep)) \
			for f in files if f not in exclude_files and not f.endswith(('.aux','.log','.toc','.lof','.lot','.out','.bbl','.blg','.xmpdata','.xmpi'))]; \
		zf.close()"
	@echo "Archivio pronto per Overleaf: tesi_overleaf.zip"

clean:
	rm -f *.aux *.bbl *.blg *.fdb_latexmk *.fls *.lof *.log *.lot *.out *.toc *.xmpdata *.xmpi
	rm -f frontmatter/*.aux chapters/*.aux appendices/*.aux backmatter/*.aux

distclean: clean
	rm -f $(MAIN).pdf tesi_overleaf.zip
