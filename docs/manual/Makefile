# Build the manual: make -C docs/manual
# Needs a TeX distribution with TikZ, tcolorbox and latexmk, e.g. on Ubuntu:
#   sudo apt install texlive-latex-extra texlive-pictures texlive-science \
#                    texlive-fonts-recommended latexmk
MAIN = sandra_india_manual

$(MAIN).pdf: $(MAIN).tex chapters/*.tex ../india/figures/*.png
	latexmk -pdf -interaction=nonstopmode -halt-on-error $(MAIN).tex

clean:
	latexmk -c $(MAIN).tex

.PHONY: clean
