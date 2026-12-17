# Tesi di Laurea — Università degli Studi di Salerno (UniSA)

**Autore:** Arjel Buzi  
**Template di base:** Università degli Studi di Salerno (ispirato al template ufficiale `SeSaLabUnisa/Template-tesi`, con logo vettoriale ufficiale UniSA e supporto PDF/A-2b).

## Architettura Modulare del Progetto

La tesi è organizzata con una separazione netta delle responsabilità:

- `main.tex` — Entry point minimale che assembla il documento.
- `config/`
  - `metadata.tex` — **Unico punto di modifica** per titolo, autore, matricola, relatore, dipartimento e anno accademico.
  - `packages.tex` — Gestione centralizzata dei pacchetti (compatibile sia con TeX Live minimale locale sia con Overleaf / TeX Live completo).
  - `layout.tex` — Margini UniSA (A4, `bindingoffset=10mm`), interlinea 1.5, stili di capitolo, intestazioni e ambiente abstract.
  - `macros.tex` — Macro semantiche (`\code`, `\topic`, `\node`, `\hw`) e box metodologici (`\goal`, `\rqbox`, `\rqanswer`, `\finding`).
- `frontmatter/` — `frontespizio.tex`, `dedica.tex`, `abstract.tex`, `indici.tex`.
- `chapters/` — Capitoli numerati e indipendenti (`01_introduzione.tex` ... `06_conclusioni.tex`).
- `appendices/` — Appendici tecniche (`appendice_a.tex`).
- `backmatter/` — `acronimi.tex`, `ringraziamenti.tex`.
- `bibliography/` — `references.bib` (stile IEEE).
- `assets/` — `logos/logo-unisa.pdf` e `figures/` per immagini e grafici.
- `tables/` — Cartella dedicata a eventuali tabelle esterne riutilizzabili.

## Compilazione

### Locale (Linux)
```bash
make          # Compilazione completa (pdflatex + bibtex se presente)
make quick    # Singola passata rapida
make clean    # Rimuove i file ausiliari
```

### Overleaf (Consigliato per PDF/A-2b finale per ESSE3)
Carica l'intera cartella `tesi_latex/` su Overleaf (compilatore `pdfLaTeX`). Tutti i pacchetti opzionali (`babel`, `pdfx` per PDF/A-2b, `booktabs`, `fancyhdr`, `microtype`, `listings`, `IEEEtran`) si attiveranno automaticamente.
