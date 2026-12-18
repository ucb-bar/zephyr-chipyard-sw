#!/bin/bash

mkdir -p data/full/
cp "${HIL_DATA_ZIP:?set HIL_DATA_ZIP to iiswc-ae-hil-data.zip}" data/full/
unzip -o data/full/iiswc-ae-hil-data.zip -d data/full/
rm data/full/iiswc-ae-hil-data.zip