#!/bin/bash

file=$1

if [ -z "$file" ]; then
	file="main.tex";
fi

pdflatex -shell-escape -interaction=nonstopmode $file
bibtex ${file%.tex}.aux
pdflatex -shell-escape -interaction=nonstopmode $file
pdflatex -shell-escape -interaction=nonstopmode $file
