# ============================================================================
# Makefile — Compilazione modulare della Tesi LaTeX (UniSA)
# ============================================================================

MAIN     := main
PDFLATEX := pdflatex -interaction=nonstopmode -halt-on-error
BIBTEX   := bibtex

.PHONY: all quick clean distclean

all:
	$(PDFLATEX) $(MAIN).tex
	@if command -v $(BIBTEX) >/dev/null 2>&1 && grep -q '\\bibdata' $(MAIN).aux; then \
		$(BIBTEX) $(MAIN); \
		$(PDFLATEX) $(MAIN).tex; \
	fi
	$(PDFLATEX) $(MAIN).tex

quick:
	$(PDFLATEX) $(MAIN).tex

clean:
	rm -f *.aux *.bbl *.blg *.fdb_latexmk *.fls *.lof *.log *.lot *.out *.toc *.xmpdata *.xmpi
	rm -f frontmatter/*.aux chapters/*.aux appendices/*.aux backmatter/*.aux

distclean: clean
	rm -f $(MAIN).pdf
