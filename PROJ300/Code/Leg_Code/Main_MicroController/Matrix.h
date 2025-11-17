#ifndef MATRIX_H
#define MATRIX_H

#include <Arduino.h>
#include <math.h>

class Matrix {
private:
  int rows;
  int cols;
  float* data; //Don't know required size here, so we create a pointer and wait for instantiation to tell us how big array must be

public:
  //Constructor: Creates object but no data is stored
  Matrix(){
    this->rows = 0;
    this->cols = 0;
    data = nullptr;
  }

  //Constructor: Allocates memory for a rows x cols matrix. Martix is empty
  Matrix(int rows, int cols) : rows(rows), cols(cols) {
    data = new float[rows * cols];
  }

  //Constructor: Allocates memory and fils with initial values
  Matrix(int rows, int cols, const float* initVals) : rows(rows), cols(cols) {
    data = new float[rows * cols];
    for (int i = 0; i < rows * cols; i++) {
      data[i] = initVals[i];
    }
  }

  //Copy constructor
  Matrix(const Matrix &other) : rows(other.rows), cols(other.cols) {
    data = new float[rows * cols];
    for (int i = 0; i < rows * cols; i++) {
      data[i] = other.data[i];
    }
  }

  //Overloaded '=' assignment operator
  Matrix& operator=(const Matrix &other) {
    if (this == &other)
      return *this;
    delete[] data;
    rows = other.rows;
    cols = other.cols;
    data = new float[rows * cols];
    for (int i = 0; i < rows * cols; i++) {
      data[i] = other.data[i];
    }
    return *this;
  }

  //Overloaded multiplication operator for matrix multiplication
  Matrix operator*(const Matrix &other) const {
    if (cols != other.rows) {
      Serial.println("Error: Matrix dimensions are incompatible for multiplication.");
      return Matrix(0, 0); // Return an empty matrix in case of error.
    }
    Matrix result(rows, other.cols);
    for (int i = 0; i < rows; i++) {
      for (int j = 0; j < other.cols; j++) {
        float sum = 0;
        for (int k = 0; k < cols; k++) {
          sum += (*this)(i, k) * other(k, j);
        }
        result(i, j) = sum;
      }
    }
    return result;
  }

  //Overleaded multiplication operator for scalar multiplication
  Matrix operator*(float scalar) const {
    Matrix result(rows, cols);
    for (int i = 0; i < rows * cols; i++) {
      result.data[i] = data[i] * scalar;
    }
    return result;
  }

  //Overloaded addition operator for matrix addition
  Matrix operator+(const Matrix &other) const {
    if (rows != other.rows || cols != other.cols) {
      Serial.println("Error: Matrices must have the same dimensions for addition.");
      return Matrix(0, 0); // Return an empty matrix in case of error
    }
    Matrix result(rows, cols);
    for (int i = 0; i < rows; i++) {
      for (int j = 0; j < cols; j++) {
        result(i, j) = (*this)(i, j) + other(i, j);
      }
    }
    return result;
  }

  //Overloaded subtraction operator for matrix subtraction
  Matrix operator-(const Matrix &other) const {
    if (rows != other.rows || cols != other.cols) {
      Serial.println("Error: Matrices must have the same dimensions for subtraction.");
      return Matrix(0, 0); // Return an empty matrix in case of error
    }
    Matrix result(rows, cols);
    for (int i = 0; i < rows; i++) {
      for (int j = 0; j < cols; j++) {
        result(i, j) = (*this)(i, j) - other(i, j);
      }
    }
    return result;
  }

  //Access operator (non-const) to access matrix element at (r, c)
  float& operator()(int r, int c) {
    return data[r * cols + c];
  }

  //Access operator (const) for read-only access
  const float& operator()(int r, int c) const {
    return data[r * cols + c];
  }

  //Function to set all elements to a given value
  void fill(float value) {
    for (int i = 0; i < rows * cols; i++) {
      data[i] = value;
    }
  }

  //Function to horizontally join this matrix to another (appending columns)
  void joinHorizontal(const Matrix &other) {
    if (rows != other.rows) {
      Serial.println("Error: joinHorizontal - Matrices must have the same number of rows.");
      return;
    }
    int newCols = cols + other.getCols();
    float* newData = new float[rows * newCols];
    
    //Copy existing data into newData
    for (int i = 0; i < rows; i++) {
      for (int j = 0; j < cols; j++) {
        newData[i * newCols + j] = (*this)(i, j);
      }
    }
    
    //Append data from the other matrix
    for (int i = 0; i < rows; i++) {
      for (int j = 0; j < other.getCols(); j++) {
        newData[i * newCols + cols + j] = other(i, j);
      }
    }
    
    //Delete the old data array
    delete[] data;
    data = newData;
    cols = newCols;
  }

  //Function to vertically join this matrix to another (appending rows)
  void joinVertical(const Matrix &other) {
    if (cols != other.getCols()) {
      Serial.println("Error: joinVertical - Matrices must have the same number of columns.");
      return;
    }
    
    int newRows = rows + other.getRows();
    float* newData = new float[newRows * cols];
    
    //Copy existing data into newData
    for (int i = 0; i < rows; i++) {
      for (int j = 0; j < cols; j++) {
        newData[i * cols + j] = (*this)(i, j);
      }
    }
    
    //Append data from the other matrix
    for (int i = 0; i < other.getRows(); i++) {
      for (int j = 0; j < cols; j++) {
        newData[(rows + i) * cols + j] = other(i, j);
      }
    }
    
    //Delete the old data array and update the matrix dimensions
    delete[] data;
    data = newData;
    rows = newRows;
  }

  //Function to copy a given row into a new dynamically allocated array
  float* copyRow(int rowIndex) const {
    if (rowIndex < 0 || rowIndex >= rows) {
      Serial.println("Error: Row index out of range.");
      return nullptr;
    }
    float* rowCopy = new float[cols];
    for (int j = 0; j < cols; j++) {
      rowCopy[j] = (*this)(rowIndex, j);
    }
    return rowCopy;
  }

  //When we initialise an empty Matrix, we need to give it a size before assigning values to it
  void reSize(int newRows, int newCols) {
    delete[] data; //Just to be sure the Matrix is empty
    rows = newRows;
    cols = newCols;
    data = new float[rows * cols];
  }

  //Function to compute the determinant of a square matrix using recursive expansion
  float determinant() const {
    if (rows != cols) {
      Serial.println("Error: Determinant undefined for non-square matrices.");
      return 0;
    }
    //Base case for 1x1 matrix
    if (rows == 1) {
      return (*this)(0, 0);
    }
    //Base case for 2x2 matrix
    if (rows == 2) {
      return (*this)(0, 0) * (*this)(1, 1) - (*this)(0, 1) * (*this)(1, 0);
    }
    float det = 0;
    //Expand along the first row
    for (int j = 0; j < cols; j++) {
      Matrix minor = getMinor(0, j);
      //Cofactor sign alternates with column index
      float cofactor = ((j % 2 == 0) ? 1 : -1) * (*this)(0, j) * minor.determinant();
      det += cofactor;
    }
    return det;
  }

  //Function to extract the minor matrix by removing a given row and column
  Matrix getMinor(int rowToRemove, int colToRemove) const {
    Matrix minor(rows - 1, cols - 1);
    int rMinor = 0;
    for (int i = 0; i < rows; i++) {
      if (i == rowToRemove) continue;
      int cMinor = 0;
      for (int j = 0; j < cols; j++) {
        if (j == colToRemove) continue;
        minor(rMinor, cMinor) = (*this)(i, j);
        cMinor++;
      }
      rMinor++;
    }
    return minor;
  }

  //Function to compute the transpose of the matrix
  Matrix transpose() const {
    Matrix result(cols, rows);
    for (int i = 0; i < rows; i++) {
      for (int j = 0; j < cols; j++) {
        result(j, i) = (*this)(i, j);
      }
    }
    return result;
  }

  //Function to calculate the inverse of the matrix using the determinant method
  Matrix inverse() const {
    if (rows != cols) {
      Serial.println("Error: Inverse undefined for non-square matrices.");
      return Matrix(0, 0);
    }
    
    float det = determinant();
    if (fabs(det) < 1e-6) {
      Serial.println("Error: Matrix is singular, cannot compute inverse.");
      return Matrix(0, 0);
    }
    
    //Create the matrix of cofactors
    Matrix cof(rows, cols);
    for (int i = 0; i < rows; i++) {
      for (int j = 0; j < cols; j++) {
        Matrix minor = getMinor(i, j);
        float minorDet = minor.determinant();
        //The cofactor is (-1)^(i+j) multiplied by the determinant of the minor
        cof(i, j) = ((i + j) % 2 == 0 ? 1.0f : -1.0f) * minorDet;
      }
    }
    
    //The adjugate is the transpose of the cofactor matrix
    Matrix adj = cof.transpose();
    
    //Multiply the adjugate by 1/det to get the inverse
    Matrix inv(rows, cols);
    for (int i = 0; i < rows; i++) {
      for (int j = 0; j < cols; j++) {
        inv(i, j) = adj(i, j) / det;
      }
    }
    return inv;
  }

  //Read-only accessor for the number of rows
  int getRows() const {
    return rows;
  }

  //Read-only accessor for the number of columns
  int getCols() const {
    return cols;
  }

  //Read-only accessor for the data pointer
  const float* getData() const {
    return data;
  }

  // Function to print the matrix to Serial
  void print() const {
    for (int i = 0; i < rows; i++) {
      for (int j = 0; j < cols; j++) {
        Serial.print((*this)(i, j));
        Serial.print("\t");
      }
      Serial.println();
    }
  }

  //Function to delete a row at the specified index from the matrix
  void deleteRow(int rowIndex) {
    if (rowIndex < 0 || rowIndex >= rows) {
      Serial.println("Error: Row index out of range for deletion.");
      return;
    }
    int newRows = rows - 1;
    //Allocate new array with one fewer row
    float* newData = new float[newRows * cols];

    //Copy rows before the deleted row
    for (int i = 0; i < rowIndex; i++) {
      for (int j = 0; j < cols; j++) {
        newData[i * cols + j] = (*this)(i, j);
      }
    }
    //Copy rows after the deleted row
    for (int i = rowIndex + 1; i < rows; i++) {
      for (int j = 0; j < cols; j++) {
        newData[(i - 1) * cols + j] = (*this)(i, j);
      }
    }

    //Delete old data and update matrix dimensions
    delete[] data;
    data = newData;
    rows = newRows;
  }

  //Function to delete a column at the specified index from the matrix
  void deleteColumn(int colIndex) {
    if (colIndex < 0 || colIndex >= cols) {
      Serial.println("Error: Column index out of range for deletion.");
      return;
    }
    int newCols = cols - 1;
    float* newData = new float[rows * newCols];
    
    //For each row, copy over every column except the one to delete
    for (int i = 0; i < rows; i++) {
      int newCol = 0; //New column index
      for (int j = 0; j < cols; j++) {
        if (j == colIndex) continue;  //Skip the column to delete
        newData[i * newCols + newCol] = (*this)(i, j);
        newCol++;
      }
    }
    
    //Delete old data and update matrix dimensions
    delete[] data;
    data = newData;
    cols = newCols;
  }

  //Destructor
  ~Matrix() {
    delete[] data;
  }
};

#endif
